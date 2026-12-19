#pragma once
#include "staging.h"

enum { IMU_OK, IMU_STARTING, IMU_NO_ACK, IMU_ID, IMU_CONFIG,
       IMU_BUS, IMU_NO_DATA, IMU_STALE, IMU_BAD_DATA };
enum { IMU_POLL_MS=20, IMU_FRESH_MS=80 };
typedef struct {
    uint32_t tick;
    uint16_t seq;
    int16_t axis[6];
    uint8_t code,addr,who;
} ImuSample;

/* 0x3B..48: AX,AY,AZ,temp,GX,GY,GZ. I2C big endian, CAN little endian. */
static inline unsigned imu_unpack(ImuSample *s,const uint8_t *bytes) {
    unsigned zeros=0,ones=0;
    for(unsigned k=0;k<6;k++){
        unsigned i=2*(k+(k>=3));
        int raw=bytes[i]*256+bytes[i+1];
        zeros+=raw==0;
        ones+=raw==65535;
        s->axis[k]=(int16_t)(raw>=32768 ? raw-65536 : raw);
    }
    return zeros==6 || ones==6 ? IMU_BAD_DATA : IMU_OK;
}

/* The CAN task owns the latch. Sub-reads must use the original query ID. */
typedef struct { ImuSample held; uint8_t key,have; } ImuLatch;
static inline unsigned imu_reply(ImuLatch *l,const ImuSample *fresh,uint32_t now,
                                  uint8_t op,uint8_t q,uint8_t *out) {
    if(op==0x30) {
        if(!fresh) return 0;
        l->held=*fresh; l->key=q; l->have=1;
    } else if(!l->have || l->key!=q || op<0x31 || op>0x34) return 0;
    const ImuSample *s=&l->held;
    out[0]=op|0x80; out[1]=q; put16(out+2,s->seq);
    if(op==0x30) {
        uint32_t age=now-s->tick;
        out[4]=s->code?s->code:(uint8_t)(age>IMU_FRESH_MS?IMU_STALE:IMU_OK);
        out[5]=s->addr; out[6]=s->who; out[7]=age>255?255:(uint8_t)age;
        if(out[4]!=IMU_OK) l->have=0;
    } else if(op==0x31) put32(out+4,s->tick);
    else {
        unsigned i=2u*(op-0x32u);
        put16(out+4,(uint16_t)s->axis[i]); put16(out+6,(uint16_t)s->axis[i+1]);
    }
    return 8;
}
