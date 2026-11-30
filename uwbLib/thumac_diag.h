#ifndef THUMAC_DIAG_H
#define THUMAC_DIAG_H

#include <stdint.h>

/* EB 90, little-endian payload length, 29 little-endian words,
 * type 0x38, status 1, sequence, additive checksum. */
#define THUMAC_DIAG_VERSION       2U
#define THUMAC_DIAG_TYPE          0x38U
#define THUMAC_DIAG_WORD_COUNT    29U
#define THUMAC_DIAG_FRAME_SIZE    (4U + THUMAC_DIAG_WORD_COUNT * 4U + 4U)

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
} thumac_diag_counters_t;

extern thumac_diag_counters_t thumac_diag;

#endif
