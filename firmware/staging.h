#pragma once
#include <stdint.h>

#ifdef AB_APP
enum { STAGE_CAPACITY=16384, INACTIVE_MS=5000 };
#else
enum { STAGE_CAPACITY=10240, INACTIVE_MS=5000 };
#endif
enum { IDLE=0, RECEIVING=1, VERIFIED=2, FAILED=3 };
enum { OK=0, RANGE=1, BUSY=2, SESSION=3, OFFSET=4, LENGTH=5,
       CONFLICT=6, INCOMPLETE=7, BAD_CRC=8, EXPIRED=9 };
typedef struct {
    uint32_t expected_crc, actual_crc, last_ms;
    uint16_t length, next;
    uint8_t token, state, result;
} Transfer;
static inline uint16_t get16(const uint8_t *p) { return p[0] | ((uint16_t)p[1]<<8); }
static inline uint32_t get32(const uint8_t *p) { return get16(p) | ((uint32_t)get16(p+2)<<16); }
static inline void put16(uint8_t *p,uint16_t n) { p[0]=(uint8_t)n; p[1]=(uint8_t)(n>>8); }
static inline void put32(uint8_t *p,uint32_t n) { put16(p,(uint16_t)n); put16(p+2,(uint16_t)(n>>16)); }
uint32_t crc32_iso(const uint8_t *bytes,uint32_t length);
void transfer_expire(Transfer *t, uint32_t now);
/* One transfer on the dedicated node. No flash API, jump or external address. */
unsigned transfer_cmd(Transfer *t,const uint8_t *p,unsigned len,uint32_t now,uint8_t *out);
