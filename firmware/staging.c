#include "staging.h"
#include <string.h>

#ifdef STM32G431xx
__attribute__((section(".staging"),aligned(4)))
#endif
static uint32_t words[STAGE_CAPACITY/4];

uint32_t crc32_iso(const uint8_t *bytes,uint32_t length) {
    uint32_t crc=0xffffffffUL;
    for(uint32_t i=0;i<length;++i) {
        crc^=bytes[i];
        for(unsigned b=0;b<8;++b)
            crc=(crc>>1) ^ ((crc&1u) ? 0xedb88320UL : 0u);
    }
    return ~crc;
}

void transfer_expire(Transfer *t,uint32_t now) {
    if(t->state==RECEIVING && (uint32_t)(now-t->last_ms)>=INACTIVE_MS) {
        t->state=FAILED;
        t->result=EXPIRED;
    }
}

static unsigned begin(Transfer *t,const uint8_t *p,unsigned len,uint32_t now) {
    if(len!=8) return LENGTH;
    uint16_t size=get16(p+2);
    if(!p[1] || !size || size>STAGE_CAPACITY) return RANGE;
    if(t->token==p[1] && t->state!=IDLE) {
        /* A repeated begin must not discard accepted chunks. */
        if(t->length!=size || t->expected_crc!=get32(p+4)) return CONFLICT;
        if(t->state==FAILED) return t->result;
        if(t->state==RECEIVING) t->last_ms=now;
        return OK;
    }
    if(t->state==RECEIVING) return BUSY;
    *t=(Transfer){.expected_crc=get32(p+4),.last_ms=now,.length=size,
                  .token=p[1],.state=RECEIVING};
    return OK;
}
static unsigned chunk(Transfer *t,const uint8_t *p,unsigned len,uint32_t now) {
    if(t->state!=RECEIVING) return SESSION;
    if(len<5 || len>8) return LENGTH;
    unsigned off=get16(p+2);
    if(off>=t->length || (off&3u) || off>t->next) return OFFSET;
    unsigned left=t->length-off;
    unsigned n=left<4 ? left:4;
    if(len!=4+n) return LENGTH;
    uint32_t word=0;
    for(unsigned i=0;i<n;++i) word|=(uint32_t)p[4+i]<<(i*8);
    if(off<t->next) {
        if(words[off/4]!=word) return CONFLICT;
    } else {
        words[off/4]=word; /* complete aligned store, including a padded tail */
        t->next=(uint16_t)(off+n);
    }
    t->last_ms=now;
    return OK;
}
static unsigned finish(Transfer *t,unsigned len) {
    if(len!=2) return LENGTH;
    if(t->state==FAILED || t->state==VERIFIED) return t->result;
    if(t->next!=t->length) return INCOMPLETE;
    t->actual_crc=crc32_iso((const uint8_t*)words,t->length);
    t->result=t->actual_crc==t->expected_crc ? OK : BAD_CRC;
    t->state=t->result==OK ? VERIFIED : FAILED;
    return t->result;
}
unsigned transfer_cmd(Transfer *t,const uint8_t *p,unsigned len,uint32_t now,uint8_t *out) {
    transfer_expire(t,now);
    if(len<2 || len>8 || p[0]<0x10 || p[0]>0x13) return 0;
    unsigned status;
    if(p[0]==0x10) status=begin(t,p,len,now);
    else if(!p[1] || p[1]!=t->token || t->state==IDLE) status=SESSION;
    else if(p[0]==0x11) status=chunk(t,p,len,now);
    else if(p[0]==0x12) status=finish(t,len);
    else if(len!=2) status=LENGTH;
    else {
        *t=(Transfer){0};
        status=OK;
    }
    out[0]=p[0]|0x80u;
    out[1]=p[1];
    out[2]=(uint8_t)status;
    out[3]=t->state;
    if(p[0]==0x12) put32(out+4,status==SESSION ? 0u : t->actual_crc);
    else {
        put16(out+4,t->next);
        put16(out+6,p[0]==0x11 && len>=4 ? get16(p+2) : t->length);
    }
    return 8;
}
