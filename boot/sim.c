#include "policy.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static unsigned interrupted;
static void commit_model(const BootState *current,const BootState *updated) {
    /* Two independent arrays. Cut a write at every prefix length, from an
     * empty destination through the last byte of the marker. */
    uint8_t old[RECORD_SIZE],dest[RECORD_SIZE],next[RECORD_SIZE],decoded[RECORD_SIZE];
    pack_state(current,old);
    pack_state(updated,next);
    BootState recovered;
    for(unsigned n=0;n<=RECORD_SIZE;++n) {
        memset(dest,0xff,sizeof dest);
        memcpy(dest,next,n);
        const int pick=n<RECORD_SIZE ? 0:1;
        assert(select_copy(old,dest,&recovered)==pick);
        assert(select_copy(dest,old,&recovered)==1-pick);
        pack_state(&recovered,decoded);
        assert(memcmp(decoded,pick?next:old,sizeof decoded)==0);
        if(!pick) ++interrupted;
    }
    for(unsigned i=0;i<RECORD_SIZE;++i) {
        dest[i]^=1;
        assert(select_copy(old,dest,&recovered)==0);
        dest[i]^=1;
    }
}
int main(void) {
    BootState a={1,101,0,SLOT_A,NO_SLOT,STABLE},ready,trial,b,ignored;
    assert(choose_boot(&a,true,false).slot==SLOT_A);
    assert(!propose(&a,SLOT_A,102,&ignored));
    assert(propose(&a,SLOT_B,102,&ready));
    commit_model(&a,&ready);
    BootDecision d=choose_boot(&ready,true,true);
    assert(d.commit_first && d.slot==SLOT_B && d.next.phase==TRIAL);
    trial=d.next;
    commit_model(&ready,&trial);
    assert(!confirm_trial(&trial,SLOT_A,102,true,&ignored));
    assert(!confirm_trial(&trial,SLOT_B,101,true,&ignored));
    assert(!confirm_trial(&trial,SLOT_B,102,false,&ignored));
    assert(confirm_trial(&trial,SLOT_B,102,true,&b));
    commit_model(&trial,&b);
    assert(choose_boot(&b,true,false).slot==SLOT_B);
    puts("PASS simulation: stable A -> candidate B -> trial B -> healthy confirmation -> stable B");
    d=choose_boot(&trial,true,true);
    assert(d.commit_first && d.slot==SLOT_A && d.next.phase==STABLE && d.next.stable_image==101);
    commit_model(&trial,&d.next);
    assert(!confirm_trial(&d.next,SLOT_B,102,true,&ignored));
    puts("PASS simulation: restart without confirmation -> A, reject late confirmation");
    d=choose_boot(&ready,true,false);
    assert(d.slot==SLOT_A && d.next.phase==STABLE);
    assert(choose_boot(&ready,false,true).slot==NO_SLOT);
    assert(propose(&b,SLOT_A,103,&ready));
    assert(choose_boot(&ready,true,true).slot==SLOT_A);
    puts("PASS simulation: invalid candidate, no trusted fallback, reverse B -> A upgrade");
    a.generation=UINT32_MAX;
    assert(propose(&a,SLOT_B,103,&ready));
    assert(ready.generation==0);
    commit_model(&a,&ready);
    uint8_t x[RECORD_SIZE],y[RECORD_SIZE];
    memset(x,0xff,sizeof x);memset(y,0xff,sizeof y);
    assert(select_copy(x,y,&ignored)<0);
    a.generation=0;
    pack_state(&a,x);pack_state(&ready,y);
    assert(select_copy(x,y,&ignored)<0);
    puts("PASS simulation: generation wrap, missing records and conflicting generations");
    printf("PASS %u interrupted record writes (5 transitions x 32 prefixes); RAM simulation only, no Flash I/O\n",interrupted);
}
