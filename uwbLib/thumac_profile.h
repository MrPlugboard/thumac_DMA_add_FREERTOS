#ifndef THUMAC_PROFILE_H
#define THUMAC_PROFILE_H

#include <stdint.h>

/* One writer per slot. Read the counters only while the target is halted. */
typedef struct {
    volatile uint32_t calls;
    volatile uint64_t total_cycles;
    volatile uint32_t min_cycles;
    volatile uint32_t max_cycles;
    volatile uint32_t task_switched_calls;
} thumac_profile_slot_t;

typedef struct {
    thumac_profile_slot_t uwb_init;
    thumac_profile_slot_t aoa;
    thumac_profile_slot_t imu;
    thumac_profile_slot_t uwb_report;
    thumac_profile_slot_t uart_cmd;
    thumac_profile_slot_t uwb_irq;
    thumac_profile_slot_t timer0;
    thumac_profile_slot_t timer1;
} thumac_profile_t;

extern thumac_profile_t thumac_profile;
extern volatile uint32_t thumac_profile_switch_count;

static inline void thumac_profile_record(thumac_profile_slot_t *slot,
                                         uint32_t elapsed_cycles,
                                         uint32_t switched)
{
    if (slot->calls == 0 || elapsed_cycles < slot->min_cycles)
        slot->min_cycles = elapsed_cycles;
    if (elapsed_cycles > slot->max_cycles)
        slot->max_cycles = elapsed_cycles;
    slot->total_cycles += elapsed_cycles;
    slot->task_switched_calls += (switched != 0);
    slot->calls++;
}

#endif
