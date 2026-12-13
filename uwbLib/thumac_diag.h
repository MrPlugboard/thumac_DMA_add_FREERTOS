#ifndef THUMAC_DIAG_H
#define THUMAC_DIAG_H

#include <stdint.h>

/* EB 90, little-endian payload length, little-endian words,
 * type 0x38, status 1, sequence, additive checksum. */
#define THUMAC_DIAG_VERSION       7U
#define THUMAC_DIAG_TYPE          0x38U
#define THUMAC_DIAG_WORD_COUNT    122U
#define THUMAC_DIAG_FRAME_SIZE    (4U + THUMAC_DIAG_WORD_COUNT * 4U + 4U)

enum {
    TDMA_TX_WRITE_DATA,
    TDMA_TX_SET_DELAY,
    TDMA_TX_SET_LENGTH,
    TDMA_TX_OPEN,
    TDMA_TX_START,
    TDMA_TX_STAGE_COUNT
};

enum {
    TDMA_TX_TIMER_LEAD,
    TDMA_TX_TASK_LEAD,
    TDMA_TX_COMMAND_LEAD,
    TDMA_TX_LEAD_COUNT
};

enum {
    TDMA_TX_CYCLES_DISPATCH,
    TDMA_TX_CYCLES_SLOT,
    TDMA_TX_CYCLES_PRECHECK,
    TDMA_TX_CYCLES_CLEAR_RX,
    TDMA_TX_CYCLES_WRITE_DATA,
    TDMA_TX_CYCLES_CONFIGURE,
    TDMA_TX_CYCLES_START_CALL,
    TDMA_TX_CYCLES_TO_START,
    TDMA_TX_CYCLES_READ_CLOCK,
    TDMA_TX_CYCLES_ADJUST_TIMER,
    TDMA_TX_CYCLES_OTHER_IRQ,
    TDMA_TX_CYCLES_NOTIFY,
    TDMA_TX_CYCLE_STAGE_COUNT
};

typedef struct {
    uint32_t samples;
    int32_t min_lead[TDMA_TX_LEAD_COUNT];
    int32_t max_lead[TDMA_TX_LEAD_COUNT];
    int32_t max_elapsed[TDMA_TX_LEAD_COUNT - 1U];
    uint32_t sum_cycles[TDMA_TX_CYCLE_STAGE_COUNT];
    uint32_t max_cycles[TDMA_TX_CYCLE_STAGE_COUNT];
} thumac_tx_lead_window_t;

typedef struct {
    volatile uint32_t timer0_events;
    volatile uint32_t timer1_events;
    volatile uint32_t timer_rx_pending;
    volatile uint32_t timer_tx_attempts;
    volatile uint32_t timer_tx_failures;
    volatile uint32_t mac_tx_attempts;
    volatile uint32_t mac_tx_failures;
    volatile uint32_t tx_ok;
    volatile uint32_t rx_timeouts;
    volatile uint32_t rx_errors;
    volatile uint32_t chip_irq_events;
    volatile uint32_t chip_service_calls;
    volatile uint32_t max_chip_queue_cycles;
    volatile uint32_t max_timer0_cycles;
    volatile uint32_t superframes;
    volatile uint32_t report_calls;
    volatile uint32_t uart_dropped_frames;
    volatile uint32_t uart_start_errors;
    volatile uint32_t max_timer0_entry_late_ticks;
    volatile uint32_t max_failed_entry_late_ticks;
    volatile uint32_t max_timer0_pre_tx_cycles;
    volatile uint32_t max_failed_pre_tx_cycles;
    volatile uint32_t max_timer0_start_tx_cycles;
    volatile uint32_t max_failed_start_tx_cycles;
    volatile uint32_t failed_tx_stage_mask;
    volatile uint32_t tdma_tx_slots;
    volatile uint32_t tdma_tx_warmup;
    volatile uint32_t tdma_tx_no_sync;
    volatile uint32_t tdma_tx_no_target;
    volatile uint32_t tdma_tx_unlocked;
    volatile uint32_t tdma_tx_bad_lead;
    volatile uint32_t tdma_ref_rx;
    volatile uint32_t tdma_resync_failures;
    volatile uint32_t tdma_root_rebases;
    volatile uint64_t tdma_max_sync_error_ticks;
    volatile uint32_t tdma_tx_stage_failures[TDMA_TX_STAGE_COUNT];
    volatile uint32_t tdma_tx_hpdwarn;
    volatile uint32_t tdma_tx_txerr;
    volatile uint32_t tdma_tx_last_fail_status;
    volatile uint32_t tdma_tx_last_fail_state;
    volatile thumac_tx_lead_window_t tdma_tx_accepted;
    volatile thumac_tx_lead_window_t tdma_tx_rejected;
    volatile int32_t tdma_reference_rate_ppm;
    volatile uint32_t tdma_reference_rate_updates;
    volatile uint32_t tdma_antenna_rx_ok[2];
    volatile uint32_t tdma_antenna_rx_error[2];
} thumac_diag_counters_t;

extern thumac_diag_counters_t thumac_diag;

#endif
