/* Single-bank G431CB. Only the inactive slot prefix and the older
 * metadata page may be changed. No option-byte operations here. */
#include "stm32g4xx.h"
#include "layout.h"
#include <string.h>

extern uint32_t __stack_top, __bss_start, __bss_end, __data_load, __data_start, __data_end;
void Reset_Handler(void);
static void stop(void) { for(;;) __WFI(); }
__attribute__((section(".isr_vector"),used))
const uintptr_t vectors[]={ (uintptr_t)&__stack_top,(uintptr_t)Reset_Handler,
    (uintptr_t)stop,(uintptr_t)stop,(uintptr_t)stop,(uintptr_t)stop,(uintptr_t)stop };
static const uint8_t *bytes(uint32_t addr){return (const uint8_t*)(uintptr_t)addr;}
static bool valid_slot(uint8_t slot,uint32_t image) {
    if(slot>SLOT_B) return false;
    uint32_t base=slot_base(slot);
    const uint8_t *data=bytes(base);
    return image_valid(data,get32(data+HEAD_OFFSET+8),base,image);
}
static uint32_t flags(void) {
    return FLASH_SR_OPERR|FLASH_SR_PROGERR|FLASH_SR_WRPERR|FLASH_SR_PGAERR|
           FLASH_SR_SIZERR|FLASH_SR_PGSERR|FLASH_SR_MISERR|FLASH_SR_FASTERR|
           FLASH_SR_RDERR|FLASH_SR_OPTVERR;
}
static bool wait_ready(void) {
    while(FLASH->SR & FLASH_SR_BSY) {}
    uint32_t sr=FLASH->SR;
    FLASH->SR=FLASH_SR_EOP|flags();
    if(sr&flags()) { REPORT->fault=sr&flags(); return false; }
    return true;
}
static bool replace_region(uint32_t base,const uint8_t *data,uint32_t len,
                           const BootState *state,int newest) {
    if(newest!=0 && newest!=1) return false;
    bool meta=(base==(newest?META0:META1) && len==RECORD_SIZE);
    bool inactive=(state->phase==STABLE && state->stable_slot<2 &&
                   base==slot_base(state->stable_slot^1u) && len>=HEAD_OFFSET+24 && len<=LIMIT_BYTES);
    if((!meta && !inactive) || (len&7u) || (base%PAGE_BYTES)) return false;
    if((DBGMCU->IDCODE&0xfffu)!=0x468 || *(const uint16_t*)FLASHSIZE_BASE!=128u) return false;
    while(FLASH->SR & FLASH_SR_BSY) {}
    if(FLASH->CR&FLASH_CR_LOCK) {
        FLASH->KEYR=0x45670123u;
        FLASH->KEYR=0xcdef89abu;
    }
    if(FLASH->CR&FLASH_CR_LOCK) return false;
    FLASH->SR=flags()|FLASH_SR_EOP;
    bool ok=true;
    for(uint32_t off=0;off<len && ok;off+=PAGE_BYTES) {
        uint32_t page=(base+off-FLASH_BASE)/PAGE_BYTES;
        if(page<8 || page>=64){ok=false;break;}
        FLASH->CR=FLASH_CR_PER|(page<<FLASH_CR_PNB_Pos);
        FLASH->CR|=FLASH_CR_STRT;
        ok=wait_ready(); FLASH->CR=0;
    }
    for(uint32_t off=0;off<len && ok;off+=8u) {
        uint32_t lo=get32(data+off), hi=get32(data+off+4);
        if(lo==0xffffffffu && hi==0xffffffffu) continue;
        FLASH->CR=FLASH_CR_PG;
        *(volatile uint32_t*)(base+off)=lo;
        __ISB();
        *(volatile uint32_t*)(base+off+4)=hi;
        ok=wait_ready(); FLASH->CR=0;
    }
    FLASH->CR=FLASH_CR_LOCK;
    __DSB(); __ISB();
    return ok && !memcmp(bytes(base),data,len);
}
static int latest(BootState *s) { return select_copy(bytes(META0),bytes(META1),s); }
static bool persist(BootState *s,int *newest,const BootState *next) {
    uint8_t rec[RECORD_SIZE];
    pack_state(next,rec);
    if(!replace_region(*newest?META0:META1,rec,sizeof rec,s,*newest)) return false;
    BootState check;
    int index=latest(&check);
    if(index!=1-*newest || check.generation!=next->generation) return false;
    *s=check; *newest=index;
    return true;
}
static void trial_deadline(void) {
    /* 1000 * 256 / fLSI ~ 8 s. Confirmation resets before expiry.
     * Without confirmation the independent watchdog starts a new boot. */
    IWDG->KR=0xcccc; IWDG->KR=0x5555;
    IWDG->PR=6; IWDG->RLR=999;
    while(IWDG->SR) {}
    IWDG->KR=0xaaaa;
}
__attribute__((naked,noreturn)) static void chain(uint32_t base) {
    __asm volatile("ldr r1,[r0]\n ldr r2,[r0,#4]\n msr msp,r1\n bx r2");
}
void Reset_Handler(void) {
    __disable_irq();
    SysTick->CTRL=0; SCB->VTOR=FLASH_BASE;
    const uint32_t *src=&__data_load;
    for(volatile uint32_t *p=&__data_start;p<&__data_end;++p) *p=*src++;
    for(volatile uint32_t *p=&__bss_start;p<&__bss_end;++p) *p=0;
    FLASH->ACR&=~(FLASH_ACR_ICEN|FLASH_ACR_DCEN);
    FLASH->ACR|=FLASH_ACR_ICRST|FLASH_ACR_DCRST;
    FLASH->ACR&=~(FLASH_ACR_ICRST|FLASH_ACR_DCRST);
    const uint32_t reset=RCC->CSR;
    RCC->CSR|=RCC_CSR_RMVF;
    *REPORT=(Report){.magic=REPORT_TAG,.reset_flags=reset,.reason=NORMAL,.running=NO_SLOT};
    const Request r=*MAIL;
    MAIL->magic=0; __DSB();
    BootState s;
    int idx=latest(&s);
    if(idx<0 || !valid_slot(s.stable_slot,s.stable_image)) {
        REPORT->reason=NO_VALID_APP;stop();
    }
    const bool requested=(reset&RCC_CSR_SFTRSTF) && !(reset&(RCC_CSR_BORRSTF|RCC_CSR_IWDGRSTF)) &&
        r.magic==REQUEST_TAG && r.generation==s.generation && r.check==request_guard(&r);
    if(requested && r.command==INSTALL && s.phase==STABLE) {
        const uint8_t target=s.stable_slot^1u;
        const uint32_t base=slot_base(target);
        const uint8_t *data=bytes(STAGE_ADDR);
        BootState next;
        if(!image_valid(data,r.size,base,r.image) || r.checksum!=crc32_iso(data,r.size) ||
           !propose(&s,target,r.image,&next)) REPORT->reason=REFUSED;
        else if(!replace_region(base,data,r.size,&s,idx) || !valid_slot(target,r.image))
            REPORT->reason=INSTALL_FAIL;
        else if(!persist(&s,&idx,&next)) REPORT->reason=JOURNAL_FAIL;
    } else if(requested && r.command==CONFIRM && s.phase==TRIAL) {
        BootState next;
        if(valid_slot(s.candidate_slot,s.candidate_image) &&
           confirm_trial(&s,s.candidate_slot,r.image,true,&next) && persist(&s,&idx,&next))
            REPORT->reason=ACCEPTED;
    }
    bool candidate_ok=s.phase==READY && valid_slot(s.candidate_slot,s.candidate_image);
    BootDecision pick=choose_boot(&s,true,candidate_ok);
    if(pick.slot==NO_SLOT){REPORT->reason=NO_VALID_APP;stop();}
    if(pick.commit_first) {
        if(!persist(&s,&idx,&pick.next)) {
            /* Never start a candidate without a verified TRIAL record. */
            pick.slot=s.stable_slot;
            REPORT->reason=JOURNAL_FAIL;
        } else REPORT->reason=s.phase==TRIAL ? TEST_BOOT : REVERTED;
    }
    REPORT->running=pick.slot; REPORT->phase=s.phase; REPORT->generation=s.generation;
    REPORT->image=pick.slot==s.stable_slot ? s.stable_image:s.candidate_image;
    if(s.phase==TRIAL && pick.slot!=s.stable_slot) trial_deadline();
    uint32_t target=slot_base(pick.slot);
    SCB->VTOR=target;__DSB();__ISB();chain(target);
}
