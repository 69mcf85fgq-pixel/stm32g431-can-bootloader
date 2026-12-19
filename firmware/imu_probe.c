/* ST-Link one-shot. No Flash operations. The normal A/B application starts
 * again on SYSRESETREQ; the result is in its otherwise idle SRAM staging area. */
#include "stm32g4xx.h"
static void imu_pause(unsigned ms) {
    uint32_t t=DWT->CYCCNT;
    while((uint32_t)(DWT->CYCCNT-t)<16000u*ms) {}
}
#include "imu_bus.h"
static void probe_reset(void);
__attribute__((used,section(".isr_vector")))
const uintptr_t vectors[2]={0x20004000u,(uintptr_t)probe_reset};

static void probe_reset(void) {
    __disable_irq();
    SysTick->CTRL=0;
    SCB->VTOR=0x20000000u;
    RCC->CR|=RCC_CR_HSION;
    while(!(RCC->CR&RCC_CR_HSIRDY)) {}
    MODIFY_REG(RCC->CFGR,RCC_CFGR_SW,RCC_CFGR_SW_HSI);
    while((RCC->CFGR&RCC_CFGR_SWS)!=RCC_CFGR_SWS_HSI) {}
    CLEAR_BIT(RCC->CFGR,RCC_CFGR_HPRE|RCC_CFGR_PPRE1|RCC_CFGR_PPRE2);
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT=0;DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    volatile uint32_t *r=(volatile uint32_t *)0x20003000u;
    for(unsigned k=0;k<16;k++) r[k]=0;
    r[0]=0x494d5501;
    ImuSample s={0};
    unsigned err=imu_init(&s);
    r[2]=s.addr;
    r[3]=s.who;
    imu_pause(50);
    for(unsigned sample=0;sample<2 && !err;sample++) {
        uint8_t data[15];
        err=imu_xfer(s.addr,0x3a,data,sizeof data);
        if(!err && !(data[0]&1)) err=IMU_NO_DATA;
        if(!err) err=imu_unpack(&s,data+1);
        if(!err) for(unsigned i=0;i<3;i++)
            r[4+sample*3+i]=(uint16_t)s.axis[2*i]|((uint32_t)(uint16_t)s.axis[2*i+1]<<16);
        imu_pause(50);
    }
    r[10]=GPIOA->IDR&0x300; r[11]=I2C2->ISR; r[12]=DWT->CYCCNT;
    r[1]=err;r[0]=0x494d55ff;
    __DSB();
    NVIC_SystemReset();
}
