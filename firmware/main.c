/* FreeRTOS CAN node. Optional A/B app sends reset requests to a separate bootloader. */
#include "stm32g4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "staging.h"

extern uint32_t __stack_top, __bss_start, __bss_end;
void Reset_Handler(void);
static void fault(void);
void xPortPendSVHandler(void);
void vPortSVCHandler(void);
void xPortSysTickHandler(void);
void FDCAN1_IT0_IRQHandler(void);
__attribute__((used, section(".isr_vector")))
const uintptr_t vectors[16+FDCAN1_IT0_IRQn+1] = {
    [0]=(uintptr_t)&__stack_top, [1]=(uintptr_t)Reset_Handler,
    [2]=(uintptr_t)fault,[3]=(uintptr_t)fault,[4]=(uintptr_t)fault,
    [5]=(uintptr_t)fault,[6]=(uintptr_t)fault,
    [11]=(uintptr_t)vPortSVCHandler,[14]=(uintptr_t)xPortPendSVHandler,
    [15]=(uintptr_t)xPortSysTickHandler,[16+FDCAN1_IT0_IRQn]=(uintptr_t)FDCAN1_IT0_IRQHandler
};
static FDCAN_HandleTypeDef bus;
struct Diagnostics {
    uint32_t magic, stage, received, queued;
    uint32_t last_seq, ignored, failed, error;
    uint32_t status, counters, tx_ok_mask, gpio_b;
    uint32_t cccr, nbtp, last_error, tick;
    uint32_t irqs, fifo_lost, queue_lost, max_pending;
    uint32_t rx_free, protocol_free, state, received_bytes;
    uint32_t length, crc, result, token;
    uint32_t assert_line, cfsr, hfsr, bfar;
};
__attribute__((section(".diag"))) static volatile struct Diagnostics d;
typedef struct { uint8_t data[8]; uint8_t len; } Packet;
enum { CAP=8 };
static StaticTask_t rx_cb, protocol_cb, idle_cb;
static StackType_t rx_stack[256], protocol_stack[320], idle_stack[configMINIMAL_STACK_SIZE];
static StaticQueue_t queue_cb;
static uint8_t queue_bytes[CAP*sizeof(Packet)];
static TaskHandle_t rx_handle, protocol_handle;
static QueueHandle_t packets;
static Transfer active;
#ifdef AB_APP
#include "../boot/app_update.h"
#ifdef SLOT_INVENTORY
#include "slot_inventory.h"
#endif
#endif
#ifdef SAMPLE_APP
#include "die_sensor_impl.h"
#ifdef IMU_APP
#include "imu_impl.h"
#endif
#endif
static void fault(void) {
    __disable_irq();
    d.stage=0xf000u|__get_IPSR(); d.cfsr=SCB->CFSR; d.hfsr=SCB->HFSR; d.bfar=SCB->BFAR;
    for(;;) {}
}
void node_assert(unsigned line) { d.assert_line=line; fault(); }
void vApplicationStackOverflowHook(TaskHandle_t task,char *name) { node_assert(0x5354414b); }
void vApplicationIdleHook(void) { __WFI(); }
void vApplicationGetIdleTaskMemory(StaticTask_t **cb,StackType_t **stack,uint32_t *size) {
    *cb=&idle_cb; *stack=idle_stack; *size=configMINIMAL_STACK_SIZE;
}
static void check(HAL_StatusTypeDef result) {
    if (result != HAL_OK) {
        d.error = bus.ErrorCode; d.stage |= 0xe000; for (;;) {}
    }
}
/* Only used for short HAL timeouts during setup at 16 MHz. */
uint32_t HAL_GetTick(void) { return DWT->CYCCNT / 16000u; }
static void configure(void) {
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY)) {}
    MODIFY_REG(RCC->CFGR, RCC_CFGR_SW, RCC_CFGR_SW_HSI);
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) {}
    CLEAR_BIT(RCC->CFGR, RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    (void)RCC->AHB2ENR;
    /* PB8 RX, PB9 TX. Set AF before enabling outputs. */
    MODIFY_REG(GPIOB->AFR[1], 0xffu, 0x99u);
    CLEAR_BIT(GPIOB->OTYPER, 0x300u);
    MODIFY_REG(GPIOB->OSPEEDR, 0xf0000u, 0xa0000u);
    MODIFY_REG(GPIOB->PUPDR, 0xf0000u, 0x10000u);
    MODIFY_REG(GPIOB->MODER, 0xf0000u, 0xa0000u);
    MODIFY_REG(RCC->CCIPR, RCC_CCIPR_FDCANSEL, RCC_CCIPR_FDCANSEL_1);
    RCC->APB1ENR1 |= RCC_APB1ENR1_FDCANEN;
    (void)RCC->APB1ENR1;
    RCC->APB1RSTR1 |= RCC_APB1RSTR1_FDCANRST;
    RCC->APB1RSTR1 &= ~RCC_APB1RSTR1_FDCANRST;
    bus.Instance = FDCAN1;
    bus.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    bus.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    bus.Init.Mode = FDCAN_MODE_NORMAL;
    bus.Init.AutoRetransmission = DISABLE;
    /* PCLK1 / (2 * (1 + 13 + 2)) = 500 kbit/s, sample point 87.5%. */
    bus.Init.NominalPrescaler = 2;
    bus.Init.NominalSyncJumpWidth = 2;
    bus.Init.NominalTimeSeg1 = 13;
    bus.Init.NominalTimeSeg2 = 2;
    bus.Init.DataPrescaler = 2;
    bus.Init.DataSyncJumpWidth = 2;
    bus.Init.DataTimeSeg1 = 13;
    bus.Init.DataTimeSeg2 = 2;
    bus.Init.StdFiltersNbr = 1;
    bus.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    d.stage = 2;
    check(HAL_FDCAN_Init(&bus));
    d.stage = 3;
    FDCAN_FilterTypeDef filter = {.IdType=FDCAN_STANDARD_ID, .FilterIndex=0,
        .FilterType=FDCAN_FILTER_MASK, .FilterConfig=FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1=0x301u, .FilterID2=0x7ffu};
    check(HAL_FDCAN_ConfigFilter(&bus, &filter));
    check(HAL_FDCAN_ConfigGlobalFilter(&bus,FDCAN_REJECT,FDCAN_REJECT,
                                      FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE));
    d.stage = 4;
    check(HAL_FDCAN_Start(&bus));
    d.nbtp=FDCAN1->NBTP;
    d.stage = 5;
}

void FDCAN1_IT0_IRQHandler(void) {
    const uint32_t ir=FDCAN1->IR & (FDCAN_IR_RF0N|FDCAN_IR_RF0L);
    if(!ir) return;
    FDCAN1->IR=ir;
    ++d.irqs;
    if(ir&FDCAN_IR_RF0L) ++d.fifo_lost;
    BaseType_t wake=pdFALSE;
    vTaskNotifyGiveFromISR(rx_handle,&wake);
    portYIELD_FROM_ISR(wake);
}

static void rx_task(void *arg) {
    NVIC_SetPriority(FDCAN1_IT0_IRQn,6);
    NVIC_ClearPendingIRQ(FDCAN1_IT0_IRQn);
    NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    FDCAN1->ILS=0;
    FDCAN1->IE=FDCAN_IE_RF0NE|FDCAN_IE_RF0LE;
    FDCAN1->ILE=FDCAN_ILE_EINT0;
    d.stage=6;
    for(;;) {
        ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
        while(FDCAN1->RXF0S&FDCAN_RXF0S_F0FL) {
            FDCAN_RxHeaderTypeDef rx;
            uint8_t bytes[64];
            if(HAL_FDCAN_GetRxMessage(&bus,FDCAN_RX_FIFO0,&rx,bytes)!=HAL_OK) {
                d.error=bus.ErrorCode; ++d.failed; break;
            }
            ++d.received;
            if(rx.IdType!=FDCAN_STANDARD_ID || rx.Identifier!=0x301 ||
               rx.RxFrameType!=FDCAN_DATA_FRAME || rx.FDFormat!=FDCAN_CLASSIC_CAN ||
               rx.DataLength<2 || rx.DataLength>8) { ++d.ignored; continue; }
            Packet p={.len=(uint8_t)rx.DataLength};
            for(unsigned i=0;i<p.len;++i) p.data[i]=bytes[i];
            if(xQueueSend(packets,&p,0)!=pdPASS) ++d.queue_lost;
            UBaseType_t n=uxQueueMessagesWaiting(packets);
            if(n>d.max_pending) d.max_pending=n;
        }
    }
}

static unsigned dispatch(const Packet *p,uint8_t *out,uint32_t now) {
    const uint8_t op=p->data[0];
#ifdef AB_APP
#ifdef SLOT_INVENTORY
    if(op==0x36 || op==0x37)
        return inventory_reply(p->data,p->len,(const uint8_t*)BASE_A,(const uint8_t*)BASE_B,out);
#endif
    if(op==INSTALL || op==CONFIRM)
        return app_control(p->data,p->len,out,&active,now);
#endif
#ifdef SAMPLE_APP
    if(op>=8 && op<=0x0e) return sensor_command(p->data,p->len,out);
#endif
#ifdef IMU_APP
    if(op>=0x30 && op<=0x35) return imu_command(p->data,p->len,out);
#endif
    if(op>=0x10) return transfer_cmd(&active,p->data,p->len,now,out);
    if(p->len!=2) return 0;
    out[0]=op|0x80; out[1]=p->data[1];
    switch(op) {
#ifdef AB_APP
    case 1: out[2]=(uint8_t)(APP_IMAGE>>16); out[3]=(uint8_t)(APP_IMAGE>>8); return 4;
    case 6:
        out[2]=(uint8_t)REPORT->running; out[3]=(uint8_t)REPORT->phase;
        put32(out+4,REPORT->generation); return 8;
    case 7:
        out[2]=(uint8_t)REPORT->reason; out[3]=(uint8_t)REPORT->fault;
        put32(out+4,REPORT->reset_flags); return 8;
#else
    case 1: out[2]=1; out[3]=1; return 4;
#endif
    case 2: out[2]=active.state; out[3]=active.result; put32(out+4,now); return 8;
    case 3:
        put16(out+2,(uint16_t)d.received); put16(out+4,(uint16_t)d.queued);
        out[6]=(uint8_t)(d.queue_lost+d.fifo_lost); out[7]=(uint8_t)d.failed; return 8;
    case 4:
        put16(out+2,(uint16_t)d.rx_free); put16(out+4,(uint16_t)d.protocol_free);
        put16(out+6,(uint16_t)d.max_pending); return 8;
    case 5:
        out[2]=active.token; out[3]=active.state;
        put16(out+4,active.next); put16(out+6,active.length); return 8;
    default: return 0;
    }
}
static void run_protocol(const Packet *p,uint32_t now) {
    uint8_t reply[8]={0};
    unsigned n=dispatch(p,reply,now);
    if(!n){ ++d.ignored; return; }
    d.last_seq=p->data[1];
    FDCAN_TxHeaderTypeDef tx={.Identifier=0x381u, .IdType=FDCAN_STANDARD_ID,
        .TxFrameType=FDCAN_DATA_FRAME,.DataLength=n,.ErrorStateIndicator=FDCAN_ESI_ACTIVE,
        .BitRateSwitch=FDCAN_BRS_OFF,.FDFormat=FDCAN_CLASSIC_CAN,
        .TxEventFifoControl=FDCAN_NO_TX_EVENTS,.MessageMarker=0};
    /* One sender. USB host uses stop-and-wait, no retry loop in this task. */
    if(HAL_FDCAN_AddMessageToTxFifoQ(&bus,&tx,reply)==HAL_OK) {
        ++d.queued;
#ifdef AB_APP
        reset_after_reply();
#endif
    } else {
        ++d.failed; d.error=bus.ErrorCode;
#ifdef AB_APP
        pending.magic=0;
#endif
    }
}
static void protocol_task(void *arg) {
    d.stage=7;
    for(;;) {
        Packet p;
        BaseType_t got=xQueueReceive(packets,&p,pdMS_TO_TICKS(100));
        const uint32_t now=xTaskGetTickCount();
        transfer_expire(&active,now);
        d.tick=now;
        d.rx_free=uxTaskGetStackHighWaterMark(rx_handle);
        d.protocol_free=uxTaskGetStackHighWaterMark(protocol_handle);
        if(got==pdPASS) run_protocol(&p,now);
        d.state=active.state; d.received_bytes=active.next; d.length=active.length;
        d.crc=active.actual_crc; d.result=active.result; d.token=active.token;
        d.status=FDCAN1->PSR; d.counters=FDCAN1->ECR; d.tx_ok_mask=FDCAN1->TXBTO;
        d.gpio_b=GPIOB->IDR&0x300u; d.cccr=FDCAN1->CCCR;
        uint32_t err=d.status&FDCAN_PSR_LEC;
        if(err && err!=7) d.last_error=err;
    }
}
void Reset_Handler(void) {
    __disable_irq();
    SysTick->CTRL=0;
#ifdef AB_APP
    SCB->VTOR=APP_BASE;
    extern uint32_t __data_load,__data_start,__data_end;
    const uint32_t *src=&__data_load;
    for(volatile uint32_t *p=&__data_start;p<&__data_end;++p) *p=*src++;
#else
    SCB->VTOR=0x20000000u;
#endif
    SCB->CPACR|=0xfu<<20;
    __DSB(); __ISB();
    for(volatile uint32_t *p=&__bss_start;p<&__bss_end;++p) *p=0;
    d=(struct Diagnostics){.magic=0x43414e32u,.stage=1};
    NVIC_SetPriorityGrouping(3);
    configure();
    packets=xQueueCreateStatic(CAP,sizeof(Packet),queue_bytes,&queue_cb);
#ifdef SAMPLE_APP
    rx_handle=xTaskCreateStatic(rx_task,"CAN-RX",256,NULL,3,rx_stack,&rx_cb);
    sensor_start();
#ifdef IMU_APP
    imu_start();
#endif
#else
    rx_handle=xTaskCreateStatic(rx_task,"CAN-RX",256,NULL,2,rx_stack,&rx_cb);
#endif
    protocol_handle=xTaskCreateStatic(protocol_task,"Session",320,NULL,1,protocol_stack,&protocol_cb);
    configASSERT(packets && rx_handle && protocol_handle);
    vTaskStartScheduler();
    fault();
}
