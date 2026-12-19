#include "policy.h"
#include "../firmware/staging.h"
#include <string.h>

static bool legal(const BootState *s) {
    if(s->stable_slot>SLOT_B || !s->stable_image) return false;
    if(s->phase==STABLE) return s->candidate_slot==NO_SLOT && !s->candidate_image;
    return (s->phase==READY || s->phase==TRIAL) &&
        s->candidate_slot==(s->stable_slot^1u) && s->candidate_image!=0 &&
        s->candidate_image!=s->stable_image;
}
void pack_state(const BootState *s,uint8_t out[RECORD_SIZE]) {
    /* Wire format, not compiler-dependent struct layout. Last eight bytes
     * represent the checksum and commit marker in the model. */
    memset(out,0,RECORD_SIZE);
    memcpy(out,"KAB1",4);
    put32(out+4,s->generation);
    out[8]=s->stable_slot; out[9]=s->candidate_slot; out[10]=s->phase;
    put32(out+12,s->stable_image); put32(out+16,s->candidate_image);
    put32(out+24,crc32_iso(out,24));
    memcpy(out+28,"DONE",4);
}
bool unpack_state(const uint8_t in[RECORD_SIZE],BootState *out) {
    if(memcmp(in,"KAB1",4)||memcmp(in+28,"DONE",4)||
       get32(in+24)!=crc32_iso(in,24) || in[11] || get32(in+20)) return false;
    BootState decoded={get32(in+4),get32(in+12),get32(in+16),in[8],in[9],in[10]};
    if(!legal(&decoded)) return false;
    *out=decoded;
    return true;
}
int select_copy(const uint8_t *x,const uint8_t *y,BootState *out) {
    BootState a,b;
    bool ax=unpack_state(x,&a), by=unpack_state(y,&b);
    if(!ax && !by) return -1;
    if(ax && by) {
        const uint32_t delta=a.generation-b.generation;
        if((!delta && memcmp(x,y,RECORD_SIZE)) || delta==0x80000000u) return -1;
        if(delta>0x80000000u) ax=false;
    }
    if(ax) { *out=a; return 0; }
    *out=b; return 1;
}
bool propose(const BootState *s,uint8_t target,uint32_t image_id,BootState *out) {
    if(!legal(s)||s->phase!=STABLE||target!=(s->stable_slot^1u)||
       !image_id||image_id==s->stable_image) return false;
    *out=*s;
    out->phase=READY;out->candidate_image=image_id;out->candidate_slot=target;
    ++out->generation; return true;
}
static BootState clear_pending(BootState state) {
    state.phase=STABLE; state.candidate_slot=NO_SLOT; state.candidate_image=0;
    ++state.generation; return state;
}
BootDecision choose_boot(const BootState *s,bool stable_valid,bool candidate_valid) {
    BootDecision r={*s,NO_SLOT,false};
    if(!legal(s)||!stable_valid) return r;
    r.slot=s->stable_slot;
    if(s->phase==STABLE) return r;
    r.commit_first=true;
    if(s->phase==READY && candidate_valid) {
        r.next.phase=TRIAL;
        ++r.next.generation;
        r.slot=s->candidate_slot;
    } else {
        /* Unconfirmed reboot or invalid candidate. */
        r.next=clear_pending(*s);
    }
    return r;
}
bool confirm_trial(const BootState *s,uint8_t running,uint32_t image_id,bool healthy,BootState *out) {
    if(!legal(s)||s->phase!=TRIAL||running!=s->candidate_slot||
       !healthy||image_id!=s->candidate_image) return false;
    BootState accepted=clear_pending(*s);
    accepted.stable_slot=running;accepted.stable_image=image_id;*out=accepted;
    return true;
}
