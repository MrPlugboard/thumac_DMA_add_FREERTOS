#ifndef THUMAC_PROFILE_H
#define THUMAC_PROFILE_H

#include <stdint.h>

/* One writer per slot. The UART snapshot copies all slots in a critical section. */
#define THUMAC_PROFILE_VERSION        4U
#define THUMAC_PROFILE_TYPE           0x39U
#define THUMAC_PROFILE_SLOT_COUNT     5U
#define THUMAC_PROFILE_WORDS_PER_SLOT 6U
#define THUMAC_PROFILE_IDLE_WORD_INDEX (2U + THUMAC_PROFILE_SLOT_COUNT * THUMAC_PROFILE_WORDS_PER_SLOT)
#define THUMAC_PROFILE_WORD_COUNT     (THUMAC_PROFILE_IDLE_WORD_INDEX + 2U)
#define THUMAC_PROFILE_FRAME_SIZE     (4U + THUMAC_PROFILE_WORD_COUNT * 4U + 4U)

typedef struct {
    volatile uint32_t calls;
    volatile uint64_t total_cycles;
    volatile uint32_t min_cycles;
    volatile uint32_t max_cycles;
    volatile uint32_t task_switched_calls;
} thumac_profile_slot_t;

typedef struct {
    thumac_profile_slot_t uwb_init;
    thumac_profile_slot_t tdma_calc;
    thumac_profile_slot_t imu;
    thumac_profile_slot_t uwb_report;
    thumac_profile_slot_t uart_cmd;
} thumac_profile_t;

typedef struct {
    volatile uint64_t total_cycles;
    volatile uint32_t started_cycles;
} thumac_profile_task_clock_t;

extern thumac_profile_t thumac_profile;

typedef struct {
    uint64_t cycles;
    uint32_t switches;
} thumac_profile_sample_t;

thumac_profile_sample_t thumac_profile_uwb_begin(void);
void thumac_profile_uwb_end(thumac_profile_slot_t *slot, thumac_profile_sample_t start);

static inline void thumac_profile_record(thumac_profile_slot_t *slot,
                                         uint64_t elapsed_cycles,
                                         uint32_t switched)
{
    uint32_t bounded = elapsed_cycles > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsed_cycles;
    if (bounded < slot->min_cycles)
        slot->min_cycles = bounded;
    if (bounded > slot->max_cycles)
        slot->max_cycles = bounded;
    slot->total_cycles += elapsed_cycles;
    slot->task_switched_calls += (switched != 0);
    slot->calls++;
}

#endif
