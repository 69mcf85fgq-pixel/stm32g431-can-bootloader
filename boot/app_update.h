#pragma once
#include "layout.h"
#include "stm32g4xx.h"

__attribute__((used,section(".app_header")))
static const uint32_t identity[4]={ HEAD_TAG, APP_BASE, 0u, APP_IMAGE };
static Request pending;

/* Installation requires a verified file, its current session and full CRC.
 * Confirmation requires the current trial slot and boot generation. */
static unsigned app_control(const uint8_t *p,unsigned n,uint8_t *out,
                            const Transfer *x,uint32_t now) {
    if(n!=8 || (p[0]!=INSTALL && p[0]!=CONFIRM)) return 0;
    uint8_t code=0;
    uint32_t image=REPORT->image;
    uint8_t running=REPORT->running;
    if(REPORT->magic!=REPORT_TAG || REPORT->image!=APP_IMAGE ||
        slot_base(running)!=APP_BASE || now<100 || p[3]!=0xa5) code=1;
    else if(p[0]==INSTALL) {
        const uint8_t *data=(const uint8_t*)STAGE_ADDR;
        if(REPORT->phase!=STABLE || p[2]!=(running^1u) ||
           x->state!=VERIFIED || x->token!=p[1] || x->length<HEAD_OFFSET+24 ||
           get32(p+4)!=x->actual_crc) code=2;
        else {
            image=get32(data+HEAD_OFFSET+12);
            if(image==APP_IMAGE || !image_valid(data,x->length,slot_base(p[2]),image)) code=3;
        }
    } else if(REPORT->phase!=TRIAL || p[2]!=running || get32(p+4)!=REPORT->generation) code=4;
    if(!code) {
        pending=(Request){REQUEST_TAG,p[0],REPORT->generation,image,
            p[0]==INSTALL?x->length:0,p[0]==INSTALL?x->actual_crc:0,0};
        pending.check=request_guard(&pending);
    }
    out[0]=p[0]|0x80; out[1]=p[1]; out[2]=code; out[3]=running;
    put32(out+4,image);
    return 8;
}
static void reset_after_reply(void) {
    if(pending.magic!=REQUEST_TAG) return;
    uint32_t start=xTaskGetTickCount();
    while(FDCAN1->TXBRP && xTaskGetTickCount()-start<50) vTaskDelay(1);
    /* If the control ACK never reached the peer do not launch an update. */
    uint32_t tx=HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&bus);
    if(!tx || !(FDCAN1->TXBTO & tx)){pending.magic=0; return;}
    *MAIL=pending;
    __DSB();
    NVIC_SystemReset();
}
