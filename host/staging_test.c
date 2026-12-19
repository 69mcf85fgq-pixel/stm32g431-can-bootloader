#include "../firmware/staging.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
int main(void) {
    assert(crc32_iso((const uint8_t*)"123456789",9)==0xcbf43926u);
    static uint8_t payload[STAGE_CAPACITY];
    for(unsigned i=0;i<sizeof payload;++i) payload[i]=(uint8_t)(i*11u+i/256u);
    uint8_t o[8], p[8]={0x10,1};
    Transfer t={0};
    assert(!transfer_cmd(&t,p,1,0,o));
    assert(transfer_cmd(&t,p,8,0,o)==8 && o[2]==RANGE);
    put16(p+2,STAGE_CAPACITY+1);
    assert(transfer_cmd(&t,p,8,0,o)==8 && o[2]==RANGE);
    put16(p+2,9);
    assert(transfer_cmd(&t,p,8,0xfffffff0u,o)==8 && o[2]==OK);
    transfer_expire(&t,INACTIVE_MS-17); assert(t.state==RECEIVING);
    transfer_expire(&t,INACTIVE_MS-16); assert(t.state==FAILED && t.result==EXPIRED);
    for(unsigned i=1;i<=11;++i) {
        unsigned n=i<10?i:STAGE_CAPACITY-(11-i);
        uint8_t sid=(uint8_t)(i+1);
        p[0]=0x10;p[1]=sid;put16(p+2,n);put32(p+4,crc32_iso(payload,n));
        assert(transfer_cmd(&t,p,8,0,o)==8 && o[2]==OK);
        for(unsigned off=0;off<n;off+=4) {
            p[0]=0x11;put16(p+2,off);
            unsigned part=n-off<4?n-off:4;
            memcpy(p+4,payload+off,part);
            assert(transfer_cmd(&t,p,4+part,off,o)==8 && o[2]==OK && get16(o+4)==off+part);
            assert(transfer_cmd(&t,p,4+part,off,o)==8 && o[2]==OK && get16(o+4)==off+part);
        }
        p[0]=0x12;
        assert(transfer_cmd(&t,p,2,n,o)==8 && o[2]==OK && o[3]==VERIFIED && get32(o+4)==crc32_iso(payload,n));
        assert(transfer_cmd(&t,p,2,n,o)==8 && o[2]==OK && o[3]==VERIFIED);
    }
    printf("PASS CRC vector, size limits, timer wraparound, 1..9, %u/%u, repeats\n",
           (unsigned)STAGE_CAPACITY-1u, (unsigned)STAGE_CAPACITY);
}
