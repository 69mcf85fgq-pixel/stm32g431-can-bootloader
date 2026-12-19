#pragma once
#include "../boot/layout.h"

/* 0x36 = A, 0x37 = B. Only the two fixed Flash regions are readable.
 * Format: opcode|0x80, cookie, major, minor, stored CRC32C (little endian).
 * A zero major denotes an invalid or empty slot. Do not trust its length. */
static inline unsigned inventory_reply(const uint8_t *request, unsigned n,
                                       const uint8_t *a,const uint8_t *b,uint8_t *out) {
    if(n!=2 || (request[0]!=0x36 && request[0]!=0x37)) return 0;
    unsigned slot=request[0]-0x36;
    const uint8_t *data=slot==SLOT_A?a:b;
    uint32_t size=get32(data+HEAD_OFFSET+8);
    uint32_t image=get32(data+HEAD_OFFSET+12);
    out[0]=request[0]|0x80;out[1]=request[1];
    out[2]=out[3]=0;put32(out+4,0);
    if((image & 0xff0000ffu)==0 && (uint8_t)(image>>16) &&
       image_valid(data,size,slot_base(slot),image)) {
        out[2]=(uint8_t)(image>>16);out[3]=(uint8_t)(image>>8);
        put32(out+4,get32(data+size-4));
    }
    return 8;
}
