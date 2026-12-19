/* Only IMU task accesses I2C2. STM32G431CBU6 PA9=SCL PA8=SDA, AF4.
 * One dedicated 3.3 V bus with external pull-ups. No GPIO bus forcing. */
#include "imu_packet.h"
static StaticTask_t imu_cb;
static TaskHandle_t imu_handle;
__attribute__((section(".sense_stack"),aligned(8))) static StackType_t imu_stack[256];
static volatile ImuSample imu_live;
static volatile uint16_t imu_errors,imu_missed;
static void imu_pause(unsigned ms) {vTaskDelay(pdMS_TO_TICKS(ms));}
#include "imu_bus.h"
static void imu_publish(ImuSample *s,unsigned code) {
    s->code=(uint8_t)code;
    s->tick=xTaskGetTickCount();
    if(!code) ++s->seq;
    taskENTER_CRITICAL();
    imu_live=*s;
    if(code && imu_errors!=UINT16_MAX) ++imu_errors;
    taskEXIT_CRITICAL();
}
static void imu_task(void *arg) {
    ImuSample s={0};
    vTaskDelay(100);
    for(;;) {
        s.addr=0;s.who=0;
        unsigned err=imu_init(&s);
        TickType_t due=xTaskGetTickCount()+40;
        unsigned old=0;
        while(!err) {
            TickType_t now=xTaskGetTickCount();
            if((int32_t)(due-now)>0) vTaskDelay(due-now);
            else if((int32_t)(now-due)>0) {
                if(imu_missed!=UINT16_MAX) ++imu_missed;
                due=now;
            }
            due+=IMU_POLL_MS;
            uint8_t buf[15]; /* status and 14 bytes in one transaction */
            err=imu_xfer(s.addr,0x3a,buf,sizeof buf);
            if(err) break;
            if(!(buf[0]&1)) {
                if(++old>=3) err=IMU_NO_DATA;
                continue;
            }
            old=0;
            err=imu_unpack(&s,buf+1);
            if(!err) imu_publish(&s,IMU_OK);
        }
        imu_publish(&s,err);
        I2C2->CR1=0;
        vTaskDelay(500);
    }
}
static void imu_start(void) {
    imu_live.code=IMU_STARTING;
    imu_handle=xTaskCreateStatic(imu_task,"IMU",256,NULL,2,imu_stack,&imu_cb);
    configASSERT(imu_handle);
}
static unsigned imu_command(const uint8_t *p,unsigned len,uint8_t *out) {
    static ImuLatch latch;
    if(len!=2) return 0;
    if(p[0]==0x35) {
        out[0]=0xb5;out[1]=p[1];
        put16(out+2,imu_errors);put16(out+4,imu_missed);
        put16(out+6,(uint16_t)uxTaskGetStackHighWaterMark(imu_handle));
        return 8;
    }
    ImuSample r={0};
    if(p[0]==0x30) {
        taskENTER_CRITICAL();
        r=imu_live;
        taskEXIT_CRITICAL();
    }
    return imu_reply(&latch,&r,xTaskGetTickCount(),p[0],p[1],out);
}
