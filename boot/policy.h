#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Hardware-independent policy. The caller owns image validation, persistent
 * storage and read-back. Nothing in this interface jumps to a physical slot. */
enum { SLOT_A=0, SLOT_B=1, NO_SLOT=255, STABLE=0, READY=1, TRIAL=2 };
typedef struct {
    uint32_t generation, stable_image, candidate_image;
    uint8_t stable_slot, candidate_slot, phase;
} BootState;
typedef struct {
    BootState next;
    uint8_t slot;
    bool commit_first;
} BootDecision;
enum { RECORD_SIZE=32 };
void pack_state(const BootState *s, uint8_t out[RECORD_SIZE]);
bool unpack_state(const uint8_t in[RECORD_SIZE], BootState *out);
int select_copy(const uint8_t *x,const uint8_t *y,BootState *out);
bool propose(const BootState *s,uint8_t target,uint32_t image_id,BootState *out);
BootDecision choose_boot(const BootState *s,bool stable_valid,bool candidate_valid);
bool confirm_trial(const BootState *s,uint8_t running,uint32_t image_id,bool healthy,BootState *out);
