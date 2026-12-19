#pragma once
#include "policy.h"
#include "../firmware/staging.h"

/* STM32G431CBU6, single bank, 64 pages of 2048 bytes. */
#define PAGE_BYTES 2048u
#define BASE_A 0x08004000u
#define BASE_B 0x08011800u
#define SLOT_BYTES (27u*PAGE_BYTES)
#define META0 0x0801F000u
#define META1 0x0801F800u
#define STAGE_ADDR 0x20000000u
#define LIMIT_BYTES 16384u
#define HEAD_OFFSET 512u
#define HEAD_TAG 0x3247384bu /* K8G2 */
#define STACK_END 0x20005800u
#define MAIL_ADDR 0x20005100u
#define REPORT_ADDR 0x20005140u
#define REQUEST_TAG 0x47555032u
#define REPORT_TAG 0x42525432u
enum { INSTALL=0x20, CONFIRM=0x21 };
enum { NORMAL=0, TEST_BOOT=1, ACCEPTED=2, REVERTED=3, INSTALL_FAIL=4,
       JOURNAL_FAIL=5, NO_VALID_APP=6, REFUSED=7 };
typedef struct {
    uint32_t magic, command, generation, image, size, checksum, check;
} Request;
typedef struct {
    uint32_t magic, running, phase, generation, image, reason, reset_flags, fault;
} Report;
#define MAIL ((volatile Request*)MAIL_ADDR)
#define REPORT ((volatile Report*)REPORT_ADDR)
static inline uint32_t slot_base(unsigned slot){return slot==SLOT_A ? BASE_A : BASE_B;}
static inline uint32_t request_guard(const Request *r){
    return crc32_iso((const uint8_t*)r,6u*sizeof(uint32_t));
}
/* Different polynomial from the transport CRC. Appending a little-endian
 * CRC32 to data and using that same CRC over the packet would give a
 * constant residue for all correctly packaged files. */
static inline uint32_t crc32c(const uint8_t *data,uint32_t size) {
    uint32_t c=0xffffffffu;
    for(uint32_t i=0;i<size;++i) {
        c^=data[i];
        for(unsigned b=0;b<8;++b) c=(c>>1)^((c&1u)?0x82f63b78u:0u);
    }
    return ~c;
}
static inline bool image_valid(const uint8_t *data,uint32_t size,uint32_t base,uint32_t image){
    if(size<HEAD_OFFSET+24 || size>LIMIT_BYTES || size%8u || !image ||
       (base!=BASE_A && base!=BASE_B)) return false;
    uint32_t entry=get32(data+4);
    const uint8_t *header=data+HEAD_OFFSET;
    if(get32(data)!=STACK_END || !(entry&1u) || entry<base+HEAD_OFFSET+16u ||
       entry>=base+size-4 || get32(header)!=HEAD_TAG || get32(header+4)!=base ||
       get32(header+8)!=size || get32(header+12)!=image) return false;
    return get32(data+size-4)==crc32c(data,size-4);
}
