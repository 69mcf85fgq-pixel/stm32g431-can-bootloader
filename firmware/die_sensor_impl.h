/* The sampling task is the only owner of ADC1. The protocol task copies
 * one published result in a critical section and never waits for a conversion. */
#include "die_sensor.h"
#include "stm32g4xx_ll_adc.h"
static StaticTask_t sense_cb;
static TaskHandle_t sense_handle;
__attribute__((section(".sense_stack"),aligned(8))) static StackType_t sense_stack[256];
static volatile DieReading live;
static volatile uint16_t bad_samples, missed_periods;
static uint16_t requested=SENSOR_DEFAULT_MS;
static FactoryCal factory_cal(void) {
    return (FactoryCal){*TEMPSENSOR_CAL1_ADDR,*TEMPSENSOR_CAL2_ADDR,*VREFINT_CAL_ADDR};
}
static void adc_delay(unsigned us) {
    /* HSI 16 MHz. At least one core cycle per iteration. */
    for(unsigned n=16u*us;n;--n) __NOP();
}
static int adc_wait(volatile uint32_t *reg,uint32_t mask,uint32_t want) {
    for(unsigned n=0;n<12000;++n) if((*reg&mask)==want) return 1;
    return 0;
}
static int adc_setup(void) {
    RCC->AHB2ENR|=RCC_AHB2ENR_ADC12EN;
    (void)RCC->AHB2ENR;
    RCC->AHB2RSTR|=RCC_AHB2RSTR_ADC12RST;
    RCC->AHB2RSTR&=~RCC_AHB2RSTR_ADC12RST;
    ADC12_COMMON->CCR=ADC_CCR_CKMODE_1; /* HCLK/2 = 8 MHz */
    ADC1->CR&=~ADC_CR_DEEPPWD;
    ADC1->CR|=ADC_CR_ADVREGEN;
    adc_delay(LL_ADC_DELAY_INTERNAL_REGUL_STAB_US+5u);
    ADC1->CR|=ADC_CR_ADCAL;
    if(!adc_wait(&ADC1->CR,ADC_CR_ADCAL,0)) return 0;
    adc_delay(3);
    ADC12_COMMON->CCR|=ADC_CCR_VREFEN|ADC_CCR_VSENSESEL;
    ADC1->SMPR2=ADC_SMPR2_SMP16|ADC_SMPR2_SMP18; /* 640.5 cycles */
    adc_delay(LL_ADC_DELAY_TEMPSENSOR_STAB_US+10u);
    ADC1->ISR=ADC_ISR_ADRDY;
    ADC1->CR|=ADC_CR_ADEN;
    return adc_wait(&ADC1->ISR,ADC_ISR_ADRDY,ADC_ISR_ADRDY);
}
static int adc_one(unsigned channel,uint16_t *value) {
    ADC1->SQR1=channel<<ADC_SQR1_SQ1_Pos;
    ADC1->ISR=ADC_ISR_EOC|ADC_ISR_EOS|ADC_ISR_OVR;
    ADC1->CR|=ADC_CR_ADSTART;
    if(!adc_wait(&ADC1->ISR,ADC_ISR_EOC,ADC_ISR_EOC) || (ADC1->ISR&ADC_ISR_OVR)) return 0;
    *value=(uint16_t)ADC1->DR;
    return adc_wait(&ADC1->CR,ADC_CR_ADSTART,0);
}
static unsigned measure(DieReading *r) {
    unsigned ts=0,ref=0;
    /* Discard first pair, average eight readings per channel. */
    for(unsigned k=0;k<=8;k++){
        uint16_t a,b;
        if(!adc_one(16,&a)||!adc_one(18,&b)) return SENSOR_TIMEOUT;
        if(k){ts+=a;ref+=b;}
    }
    r->ts_raw=(uint16_t)((ts+4)/8);
    r->ref_raw=(uint16_t)((ref+4)/8);
    return convert_die(r,factory_cal());
}
static void sense_task(void *arg) {
    int ready=0;
    uint16_t period=SENSOR_DEFAULT_MS, seq=0;
    TickType_t due=xTaskGetTickCount();
    for(;;){
        if(!ready) ready=adc_setup();
        DieReading r={.seq=++seq,.period_ms=period};
        r.code=ready ? measure(&r):SENSOR_INIT;
        r.tick=xTaskGetTickCount();
        if(r.code==SENSOR_TIMEOUT) ready=0;
        taskENTER_CRITICAL();
        live=r;
        if(r.code && bad_samples!=UINT16_MAX) ++bad_samples;
        taskEXIT_CRITICAL();
        due+=pdMS_TO_TICKS(period);
        TickType_t now=xTaskGetTickCount();
        if((int32_t)(due-now)<=0) {
            if(missed_periods!=UINT16_MAX) ++missed_periods;
            due=now+pdMS_TO_TICKS(period);
        }
        uint32_t new_period;
        if(xTaskNotifyWait(0,UINT32_MAX,&new_period,due-now)==pdTRUE) {
            period=(uint16_t)new_period;
            due=xTaskGetTickCount(); /* fresh value immediately upon a change */
        }
    }
}
static void sensor_start(void) {
    sense_handle=xTaskCreateStatic(sense_task,"ADC1",256,NULL,2,sense_stack,&sense_cb);
    configASSERT(sense_handle);
}
static unsigned sensor_command(const uint8_t *p,unsigned n,uint8_t *out) {
    /* Dedicated single master. 08 latches a snapshot; 09,0B,0C must carry
     * that same request ID. The ADC may publish while the master is reading. */
    static DieReading pinned;
    static uint8_t key,have;
    uint8_t op=p[0];
    if(n!=(op==0x0a?4u:2u)) return 0;
    out[0]=op|0x80;out[1]=p[1];
    if(op==0x0a) {
        uint16_t ms=get16(p+2);
        if(!period_ok(ms)) out[2]=1;
        else if(requested!=ms) {
            if(xTaskNotify(sense_handle,ms,eSetValueWithOverwrite)==pdPASS) requested=ms;
            else out[2]=2;
        }
        put16(out+4,requested); put16(out+6,live.seq);
        return 8;
    }
    if(op==0x0d) {
        FactoryCal f=factory_cal();
        put16(out+2,f.t30);put16(out+4,f.t130);put16(out+6,f.vref);return 8;
    }
    if(op==0x0e) {
        put16(out+2,uxTaskGetStackHighWaterMark(sense_handle));
        put16(out+4,bad_samples);put16(out+6,missed_periods);return 8;
    }
    if(op==8) {
        taskENTER_CRITICAL();
        pinned=live;
        taskEXIT_CRITICAL();
        key=p[1];have=1;
    } else if(!have || key!=p[1]) return 0;
    uint32_t now=xTaskGetTickCount();
    put16(out+2,pinned.seq);
    switch(op){
        case 8: put16(out+4,(uint16_t)pinned.temp_dC); put16(out+6,pinned.vref_mv); break;
        case 9: {
            uint32_t age=(now-pinned.tick)/10u;
            put16(out+4,pinned.period_ms);out[6]=reading_code(&pinned,now);
            out[7]=age>255?255:(uint8_t)age;
            break;
        }
        case 0x0b: put32(out+4,pinned.tick);break;
        case 0x0c: put16(out+4,pinned.ts_raw);put16(out+6,pinned.ref_raw);break;
        default: return 0;
    }
    return 8;
}
