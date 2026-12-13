#include "tdma_mac_firmware.h"
#include "tdma_mac_core.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "nrf.h"
#include "common.h"
#include "exti.h"
#include "cmd_task.h"
#include "rand_rgrsp_aoa_meas.h"
#include "uwb_report.h"
#include "thuwb_chip.h"
#include "thumac_diag.h"

#include "thumac_profile.h"

#define TDMA_TICKS_PER_US 63897.6
#define TDMA_PREP_TICKS 44728320ULL
#define TDMA_MIN_TX_LEAD_US 200U
#define TDMA_MAX_TX_LEAD_US 1000U
#define TDMA_SYNC_LOSS_ROUNDS 10U
#define TDMA_SYNC_LOCK_US 50U
#define TDMA_ROOT_REBASE_US 100U
#define TDMA_REFERENCE_CLOCK_ROUNDS 32U
#define TDMA_REFERENCE_RATE_LIMIT_PPM 300.0
#define TDMA_TIMER_FRACTION_SCALE 65536U

extern thuwb_chip_t thuwb_chip;
extern thuwb_platform_timer_t thuwb_platform_timer;
extern thuwb_platform_host_port_t thuwb_platform_host_port;
void wdt_init(void);
void feed_wdt_user(void);

typedef struct {
    uint64_t tx_target;
    uint64_t reference_dw_elapsed;
    int64_t timer_lead;
    uint32_t timer_cycles;
    uint32_t read_cycles;
    uint32_t adjust_cycles;
    uint32_t notify_cycles;
    uint32_t reference_timer_elapsed;
    uint32_t reference_epoch;
    uint8_t slot;
    uint8_t tx_allowed;
} tdma_slot_event_t;

typedef struct {
    tdma_packet_t packet;
    uint64_t stamp;
    uint32_t operation;
    int16_t phase;
    uint8_t valid;
} tdma_rx_event_t;

typedef struct {
    uint64_t stamp;
    uint32_t operation;
    uint32_t round_seq;
} tdma_tx_event_t;

static tdma_mac_core_t mac_core;
static tdma_slot_event_t slot_event;
static tdma_rx_event_t rx_event;
static tdma_tx_event_t tx_event;
static volatile uint8_t slot_pending, rx_pending, tx_pending;
static thuwb_chip_tx_channel_t *tx_channel;
static thuwb_chip_rx_channel_t *rx_channel;
static TaskHandle_t calc_task;
static TaskHandle_t mac_task;
static volatile uint32_t pending_center_seq;
static uint32_t last_reported_center;
static uint32_t first_complete_seq;
static volatile int64_t next_tx_stamp = -1;
static uint32_t nominal_half_slot_ticks;
static uint32_t slot_dw_ticks;
static uint8_t timer_runs_at_16mhz;
static uint32_t half_slot_ticks;
static uint32_t timer_elapsed_ticks;
static uint32_t reference_timer_base;
static uint64_t reference_dw_base;
static volatile uint32_t reference_epoch;
static volatile uint32_t reference_period_q16;
static uint32_t reference_fraction;
static uint8_t reference_sample_rounds, reference_active;
static volatile uint16_t listen_slots;
static uint16_t sync_loss_count;
static uint8_t timer_half_count;
static volatile uint8_t current_slot;
static volatile uint8_t sync_slot;
static volatile uint8_t antenna;
static uint8_t first_slot_zero;
static volatile uint8_t transmitting;
static uint8_t rx_busy;
static uint8_t rx_busy_slots;
static volatile uint32_t radio_operation;
static volatile uint32_t tx_round_seq;

uint8_t tdma_mac_sync_device_id(void)
{
    return sync_slot + 1U;
}

static void notify_mac_from_isr(void)
{
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(mac_task, &wake);
    portYIELD_FROM_ISR(wake);
}

/* Serialize task-side SPI with the DW3000 GPIO and TIMER1 handlers. A new
 * operation invalidates old completion events for purposes of PHY cleanup. */
static void clear_radio(void)
{
    ++radio_operation;
    rx_channel->stop_rx(rx_channel);
    rx_channel->turn_off_rx(rx_channel);
    if (transmitting) tx_channel->turn_off_tx(tx_channel);
    transmitting = 0;
}

static void start_rx_on_slot(void)
{
    if (rx_busy) {
        if (++rx_busy_slots >= TDMA_MAC_NODES) rx_busy = 0;
        return;
    }

    taskENTER_CRITICAL();
    clear_radio();
    if (rx_channel->turn_on_rx(rx_channel) == THUWB_CHIP_SUCCESS) {
        rx_channel->set_preamble_timeout(rx_channel, 0);
        rx_busy = rx_channel->start_rx(rx_channel, THUWB_CHIP_START_RX_IMMEDIATE) ==
            THUWB_CHIP_SUCCESS;
        if (!rx_busy) rx_channel->turn_off_rx(rx_channel);
    }
    rx_busy_slots = 0;
    taskEXIT_CRITICAL();
}

static void set_antenna(uint8_t value)
{
    taskENTER_CRITICAL();
    if (value == 1) { VC1_H; VC2_L; }
    else { VC1_L; VC2_H; }
    antenna = value;
    taskEXIT_CRITICAL();
}

static const tdma_round_t *previous_round(void)
{
    if (mac_core.write_seq < 2U) return NULL;
    return &mac_core.rounds[(mac_core.write_seq - 2U) % TDMA_MAC_RING];
}

/* application_demo/task_mac_loop: select the lower slot and relabel the
 * current slot on its RX event. The timer keeps running through the event. */
static void accept_reference(uint8_t slot, uint64_t rx_stamp)
{
    const tdma_round_t *previous = previous_round();
    uint64_t previous_rx = previous != NULL ? previous->local_rx[slot] : 0;
    if (slot < sync_slot) first_complete_seq = mac_core.write_seq;
    taskENTER_CRITICAL();
    sync_slot = slot;
    current_slot = slot;
    if (previous_rx == 0 || tdma_stamp_delta(rx_stamp, previous_rx) >= 0) {
        next_tx_stamp = (int64_t)(((rx_stamp +
            (uint64_t)(mac_core.self_slot - slot) * slot_dw_ticks) &
            TDMA_MAC_TIMESTAMP_MASK) & ~511ULL);
        thumac_diag.tdma_ref_rx++;
    }
    taskEXIT_CRITICAL();
}

/* Capture results while the DW3000 registers still describe this IRQ.
 * Only the MAC task applies these events to the slot and timestamp state. */
static void rx_ok(void *data)
{
    uint32_t len = 0;
    int64_t rx_stamp = 0;
    int32_t raw_phase = 0;
    (void)data;
    rx_event.operation = radio_operation;
    rx_event.valid = 0;
    if (rx_channel->get_rx_length(rx_channel, &len) == THUWB_CHIP_SUCCESS &&
        len == sizeof(rx_event.packet) &&
        rx_channel->get_rx_data(rx_channel, (uint8_t *)&rx_event.packet, len, 0) == THUWB_CHIP_SUCCESS &&
        rx_channel->get_rx_stamp(rx_channel, &rx_stamp) == THUWB_CHIP_SUCCESS) {
        rx_channel->get_rx_pdoa(rx_channel, &raw_phase);
        rx_event.stamp = (uint64_t)rx_stamp;
        rx_event.phase = (int16_t)raw_phase;
        rx_event.valid = 1;
        if (antenna >= 1U && antenna <= 2U)
            thumac_diag.tdma_antenna_rx_ok[antenna - 1U]++;
    }
    rx_pending = 1;
    notify_mac_from_isr();
}

static void tx_ok(void *data)
{
    int64_t actual_stamp = 0;
    (void)data;
    if (!transmitting) return;
    tx_channel->get_tx_stamp(tx_channel, &actual_stamp);
    tx_event.stamp = (uint64_t)actual_stamp;
    tx_event.operation = radio_operation;
    tx_event.round_seq = tx_round_seq;
    tx_pending = 1;
    thumac_diag.tx_ok++;
    notify_mac_from_isr();
}

static void signal_rx_failure(void)
{
    /* Some status bits can accompany a good RX in the same hardware IRQ. */
    if (!rx_pending || rx_event.operation != radio_operation) {
        rx_event.operation = radio_operation;
        rx_event.valid = 0;
        rx_pending = 1;
        notify_mac_from_isr();
    }
}

static void rx_timeout(void *data)
{
    (void)data;
    thumac_diag.rx_timeouts++;
    signal_rx_failure();
}

static void rx_error(void *data)
{
    (void)data;
    thumac_diag.rx_errors++;
    if (antenna >= 1U && antenna <= 2U)
        thumac_diag.tdma_antenna_rx_error[antenna - 1U]++;
    signal_rx_failure();
}

static int tx_lead_valid(int64_t lead)
{
    return lead >= (int64_t)(TDMA_MIN_TX_LEAD_US * TDMA_TICKS_PER_US) &&
           lead <= (int64_t)(TDMA_MAX_TX_LEAD_US * TDMA_TICKS_PER_US);
}

static void set_half_slot_period(uint32_t ticks)
{
    if (ticks == half_slot_ticks) return;
    half_slot_ticks = ticks;
    thuwb_platform_timer.setup_periodic(thuwb_platform_timer.private, ticks);
}

/* application_demo/thmts_mac_slot_irq_handler: its ARR interval runs twice
 * per MAC slot. Keep that exact cadence and express ARR time in TIMER1 ticks. */
static uint32_t corrected_half_slot(uint32_t base_ticks, int64_t sync_error)
{
    if (timer_runs_at_16mhz) {
        const int32_t nominal = (int32_t)nominal_half_slot_ticks;
        const int32_t minimum = 5 * nominal;
        const int32_t maximum = 15 * nominal;
        int32_t error_in_timer, interval;

        /* At 16 MHz, convert DW3000 ticks to TIMER1 ticks using 5 / 19968.
         * Beyond one slot the correction already saturates either limit,
         * even when the current interval is at the opposite limit. */
        if (sync_error > (int64_t)slot_dw_ticks) sync_error = slot_dw_ticks;
        if (sync_error < -(int64_t)slot_dw_ticks) sync_error = -(int64_t)slot_dw_ticks;
        error_in_timer = (int32_t)sync_error * 5 / 19968;
        interval = 10 * (int32_t)base_ticks + 7 * error_in_timer;
        if (interval < minimum) interval = minimum;
        if (interval > maximum) interval = maximum;
        return (uint32_t)interval / 10U;
    }

    const int64_t minimum = 5 * (int64_t)nominal_half_slot_ticks;
    const int64_t maximum = 15 * (int64_t)nominal_half_slot_ticks;
    const int64_t error_in_timer = sync_error * (2 * (int64_t)nominal_half_slot_ticks) /
        (int64_t)slot_dw_ticks;
    /* Use tenths of a tick for the original 0.7 correction and 0.5 to 1.5 limits. */
    int64_t interval = 10 * (int64_t)base_ticks + 7 * error_in_timer;
    if (interval < minimum) interval = minimum;
    if (interval > maximum) interval = maximum;
    return (uint32_t)(interval / 10);
}

static void set_reference_half_slot(int64_t phase_error)
{
    const uint32_t period_q16 = reference_period_q16;
    uint32_t ticks = phase_error == 0 ? nominal_half_slot_ticks :
        corrected_half_slot(nominal_half_slot_ticks, phase_error);
    if (period_q16 != 0U) {
        reference_fraction += period_q16 & (TDMA_TIMER_FRACTION_SCALE - 1U);
        ticks += period_q16 / TDMA_TIMER_FRACTION_SCALE +
            reference_fraction / TDMA_TIMER_FRACTION_SCALE;
        ticks -= nominal_half_slot_ticks;
        reference_fraction &= TDMA_TIMER_FRACTION_SCALE - 1U;
    }
    set_half_slot_period(ticks);
}

/* Compare programmed TIMER1 ticks against the actual DW3000 clock.
 * A TX rebase does not move either sample. */
static void sample_reference_clock(tdma_slot_event_t *slot, uint64_t dw_now)
{
    if (reference_sample_rounds != 0U &&
        reference_sample_rounds++ < TDMA_REFERENCE_CLOCK_ROUNDS) return;

    if (reference_sample_rounds != 0U) {
        slot->reference_dw_elapsed = (dw_now - reference_dw_base) & TDMA_MAC_TIMESTAMP_MASK;
        slot->reference_timer_elapsed = timer_elapsed_ticks - reference_timer_base;
        slot->reference_epoch = reference_epoch;
    }
    reference_dw_base = dw_now;
    reference_timer_base = timer_elapsed_ticks;
    reference_sample_rounds = 1U;
}

/* Estimate frequency in the MAC task after servicing the radio. */
static void update_reference_clock(const tdma_slot_event_t *slot)
{
    const uint64_t expected = (uint64_t)TDMA_REFERENCE_CLOCK_ROUNDS * TDMA_MAC_NODES * slot_dw_ticks;
    const double nominal = nominal_half_slot_ticks;
    const uint32_t previous_q16 = reference_period_q16;
    uint32_t period_q16;
    int32_t rounded_ppm;
    double period, ppm;
    if (slot->reference_dw_elapsed < expected - slot_dw_ticks ||
        slot->reference_dw_elapsed > expected + slot_dw_ticks) return;

    period = (double)slot->reference_timer_elapsed * (0.5 * (double)slot_dw_ticks) /
        (double)slot->reference_dw_elapsed;
    ppm = (period / nominal - 1.0) * 1000000.0;
    if (fabs(ppm) > TDMA_REFERENCE_RATE_LIMIT_PPM) return;
    period_q16 = (uint32_t)(period * TDMA_TIMER_FRACTION_SCALE + 0.5);
    if (previous_q16 != 0U)
        period_q16 = (uint32_t)((int64_t)previous_q16 +
            ((int64_t)period_q16 - previous_q16) / 4);
    ppm = ((double)period_q16 / (TDMA_TIMER_FRACTION_SCALE * nominal) - 1.0) * 1000000.0;
    rounded_ppm = (int32_t)(ppm + (ppm >= 0.0 ? 0.5 : -0.5));

    taskENTER_CRITICAL();
    if (slot->reference_epoch == reference_epoch && sync_slot == mac_core.self_slot) {
        reference_period_q16 = period_q16;
        thumac_diag.tdma_reference_rate_updates++;
        thumac_diag.tdma_reference_rate_ppm = rounded_ppm;
    }
    taskEXIT_CRITICAL();
}

static void check_reference_loss(void)
{
    const tdma_round_t *previous = previous_round();
    /* application_demo checks the previous subframe on permitted TX slots. */
    if (previous != NULL && previous->local_rx[sync_slot] != 0) sync_loss_count = 0;
    else if (++sync_loss_count > TDMA_SYNC_LOSS_ROUNDS) {
        taskENTER_CRITICAL();
        sync_slot = mac_core.self_slot;
        listen_slots = 0;
        taskEXIT_CRITICAL();
        sync_loss_count = 0;
        first_complete_seq = mac_core.write_seq;
    }
}

/* Keep the phase measurement and the next compare update in the timer IRQ,
 * as in the anchor. The MAC task owns the decision's RF side effects. */
static void plan_tx_slot(tdma_slot_event_t *slot, uint8_t listen_complete)
{
    const uint8_t is_reference = sync_slot == mac_core.self_slot;
    int64_t now = 0;
    int64_t sync_error = 0;
    uint64_t error_ticks;
    uint32_t adjust_start;
    thumac_diag.tdma_tx_slots++;
    if (!listen_complete) {
        set_half_slot_period(nominal_half_slot_ticks);
        thumac_diag.tdma_tx_warmup++;
        return;
    }
    if (!is_reference && next_tx_stamp < 0) {
        thumac_diag.tdma_tx_no_target++;
        return;
    }

    slot->timer_cycles = DWT->CYCCNT;
    thuwb_chip.get_systime(&now);
    slot->read_cycles = DWT->CYCCNT - slot->timer_cycles;
    slot->adjust_cycles = 0;
    if (next_tx_stamp >= 0)
        sync_error = tdma_stamp_delta((uint64_t)next_tx_stamp, (uint64_t)now + TDMA_PREP_TICKS);
    error_ticks = (uint64_t)(sync_error < 0 ? -sync_error : sync_error);
    if (error_ticks > thumac_diag.tdma_max_sync_error_ticks)
        thumac_diag.tdma_max_sync_error_ticks = error_ticks;

    if (is_reference && (next_tx_stamp < 0 ||
        error_ticks > (uint64_t)(TDMA_ROOT_REBASE_US * TDMA_TICKS_PER_US))) {
        /* Startup and recovery still use the anchor's hard rebase. */
        next_tx_stamp = (int64_t)(((uint64_t)now + TDMA_PREP_TICKS) &
            TDMA_MAC_TIMESTAMP_MASK & ~511ULL);
        thumac_diag.tdma_root_rebases++;
        sync_error = 0;
    }
    adjust_start = DWT->CYCCNT;
    if (is_reference) {
        sample_reference_clock(slot, (uint64_t)now);
        set_reference_half_slot(sync_error);
    } else {
        set_half_slot_period(corrected_half_slot(half_slot_ticks, sync_error));
    }
    slot->adjust_cycles = DWT->CYCCNT - adjust_start;

    slot->tx_target = (uint64_t)next_tx_stamp & ~511ULL;
    next_tx_stamp = (int64_t)(((uint64_t)next_tx_stamp +
        (uint64_t)TDMA_MAC_NODES * slot_dw_ticks) & TDMA_MAC_TIMESTAMP_MASK);
    if (!is_reference && error_ticks >= (uint64_t)(TDMA_SYNC_LOCK_US * TDMA_TICKS_PER_US)) {
        thumac_diag.tdma_tx_unlocked++;
        return;
    }
    slot->timer_lead = tdma_stamp_delta(slot->tx_target, (uint64_t)now);
    slot->tx_allowed = 1;
}

static int32_t lead_word(int64_t ticks)
{
    if (ticks < INT32_MIN) return INT32_MIN;
    if (ticks > INT32_MAX) return INT32_MAX;
    return (int32_t)ticks;
}

static void record_tx_lead(volatile thumac_tx_lead_window_t *window,
                           int64_t timer_lead, int64_t task_lead, int64_t command_lead,
                           const uint32_t *cycles)
{
    const int64_t lead[] = {timer_lead, task_lead, command_lead};
    uint8_t i;
    for (i = 0; i < TDMA_TX_LEAD_COUNT; ++i) {
        const int32_t ticks = lead_word(lead[i]);
        if (!window->samples || ticks < window->min_lead[i]) window->min_lead[i] = ticks;
        if (!window->samples || ticks > window->max_lead[i]) window->max_lead[i] = ticks;
    }
    for (i = 0; i < TDMA_TX_LEAD_COUNT - 1U; ++i) {
        const int32_t ticks = lead_word(lead[i] - lead[i + 1U]);
        if (!window->samples || ticks > window->max_elapsed[i]) window->max_elapsed[i] = ticks;
    }
    for (i = 0; i < TDMA_TX_CYCLE_STAGE_COUNT; ++i) {
        if (!window->samples) {
            window->sum_cycles[i] = cycles[i];
            window->max_cycles[i] = cycles[i];
        } else {
            window->sum_cycles[i] += cycles[i];
            if (cycles[i] > window->max_cycles[i]) window->max_cycles[i] = cycles[i];
        }
    }
    window->samples++;
}

static void start_tx_on_slot(const tdma_slot_event_t *slot, uint32_t task_cycles,
                             uint32_t round_seq)
{
    const uint64_t target = slot->tx_target;
    const uint8_t diag_enabled = (thumac_uart_outputs & THUMAC_UART_DIAG) != 0;
    uint8_t failed_stage = TDMA_TX_STAGE_COUNT;
    int64_t now = 0;
    int64_t task_lead = 0;
    uint32_t tx_cycles = 0, clear_cycles = 0, write_cycles = 0, config_cycles = 0;
    if (diag_enabled) tx_cycles = DWT->CYCCNT;
    /* RX timestamps are already encoded; only the TX timestamp changes here. */
    tdma_packet_t *tx_packet = tdma_core_prepare_tx(&mac_core, target);
    taskENTER_CRITICAL();
    thuwb_chip.get_systime(&now);
    task_lead = tdma_stamp_delta(target, (uint64_t)now);
    if (!tx_lead_valid(task_lead)) {
        thumac_diag.tdma_tx_bad_lead++;
        taskEXIT_CRITICAL();
        return;
    }
    if (thuwb_chip.check_status(THUWB_CHIP_STATUS_RX_SUCCESS |
        THUWB_CHIP_STATUS_RX_PHR_ERR | THUWB_CHIP_STATUS_RX_PSDU_ERR))
        thumac_diag.timer_rx_pending++;

    /* A permitted TDMA TX takes ownership of the radio at its slot. */
    if (diag_enabled) clear_cycles = DWT->CYCCNT;
    clear_radio();
    thumac_diag.timer_tx_attempts++;
    if (diag_enabled) write_cycles = DWT->CYCCNT;
    if (tx_channel->set_tx_data(tx_channel, (uint8_t *)tx_packet,
        sizeof(*tx_packet), 0) != THUWB_CHIP_SUCCESS)
        failed_stage = TDMA_TX_WRITE_DATA;
    else {
        if (diag_enabled) config_cycles = DWT->CYCCNT;
        if (tx_channel->set_delayed_tx_time(tx_channel,
            (uint32_t)(target >> 8U) & ~1U) != THUWB_CHIP_SUCCESS)
            failed_stage = TDMA_TX_SET_DELAY;
        else if (tx_channel->set_tx_length(tx_channel, sizeof(*tx_packet)) != THUWB_CHIP_SUCCESS)
            failed_stage = TDMA_TX_SET_LENGTH;
        else if (tx_channel->turn_on_tx(tx_channel) != THUWB_CHIP_SUCCESS)
            failed_stage = TDMA_TX_OPEN;
    }
    if (failed_stage == TDMA_TX_STAGE_COUNT) {
        thuwb_chip_ret_code_t result;
        if (diag_enabled && tx_channel->start_tx_with_diag != NULL) {
            thuwb_chip_tx_start_diag_t status = {0};
            const uint32_t start_cycles = DWT->CYCCNT;
            result = tx_channel->start_tx_with_diag(tx_channel, THUWB_CHIP_START_TX_DELAYED, &status);
            const uint32_t return_cycles = DWT->CYCCNT;
            if (status.command_issued) {
                const int64_t command_lead = tdma_stamp_delta(target, status.command_stamp);
                const uint32_t cycles[TDMA_TX_CYCLE_STAGE_COUNT] = {
                    task_cycles - slot->timer_cycles,
                    tx_cycles - task_cycles,
                    clear_cycles - tx_cycles,
                    write_cycles - clear_cycles,
                    config_cycles - write_cycles,
                    start_cycles - config_cycles,
                    return_cycles - start_cycles,
                    start_cycles - slot->timer_cycles,
                    slot->read_cycles,
                    slot->adjust_cycles,
                    slot->notify_cycles - slot->timer_cycles - slot->read_cycles - slot->adjust_cycles,
                    task_cycles - slot->notify_cycles
                };
                if (result == THUWB_CHIP_SUCCESS)
                    record_tx_lead(&thumac_diag.tdma_tx_accepted, slot->timer_lead,
                                   task_lead, command_lead, cycles);
                else {
                    record_tx_lead(&thumac_diag.tdma_tx_rejected, slot->timer_lead,
                                   task_lead, command_lead, cycles);
                    thumac_diag.tdma_tx_hpdwarn += status.hpdwarn;
                    thumac_diag.tdma_tx_txerr += status.txerr;
                    thumac_diag.tdma_tx_last_fail_status = status.sys_status;
                    thumac_diag.tdma_tx_last_fail_state = status.sys_state;
                }
            }
        } else {
            result = tx_channel->start_tx(tx_channel, THUWB_CHIP_START_TX_DELAYED);
        }
        if (result != THUWB_CHIP_SUCCESS) failed_stage = TDMA_TX_START;
    }
    if (failed_stage != TDMA_TX_STAGE_COUNT) {
        tx_channel->turn_off_tx(tx_channel);
        rx_busy = 0;
        thumac_diag.timer_tx_failures++;
        thumac_diag.tdma_tx_stage_failures[failed_stage]++;
    } else {
        tx_round_seq = round_seq;
        transmitting = 1;
    }
    taskEXIT_CRITICAL();
}

void tdma_mac_timer_cb(void *handler, thuwb_platform_timer_event_t event, void *context)
{
    uint8_t listen_complete, now_reference;
    (void)handler;
    (void)context;
    if (event != TIMER_CHANNEL0_MATCH) return;
    /* application_demo advances the MAC on every second timer compare. */
    if (++timer_half_count < 2U) return;
    timer_half_count = 0;
    /* Both compares in the slot used the same programmed half-period. */
    timer_elapsed_ticks += 2U * half_slot_ticks;
    thumac_diag.timer0_events++;
    current_slot = (current_slot + 1U) % TDMA_MAC_NODES;
    slot_event.slot = current_slot;
    slot_event.tx_allowed = 0;
    slot_event.reference_dw_elapsed = 0U;
    listen_complete = listen_slots >= 2U * TDMA_MAC_NODES;
    if (!listen_complete) ++listen_slots;
    now_reference = listen_complete && sync_slot == mac_core.self_slot;
    if (now_reference != reference_active) {
        reference_active = now_reference;
        ++reference_epoch;
        reference_sample_rounds = 0U;
        reference_period_q16 = 0U;
        reference_fraction = 0U;
        thumac_diag.tdma_reference_rate_ppm = 0;
    }
    if (current_slot == mac_core.self_slot) plan_tx_slot(&slot_event, listen_complete);
    else if (reference_active) set_reference_half_slot(0);
    else set_half_slot_period(nominal_half_slot_ticks);
    slot_pending = 1;
    if (slot_event.tx_allowed) slot_event.notify_cycles = DWT->CYCCNT;
    notify_mac_from_isr();
}

static void handle_slot(const tdma_slot_event_t *event, uint32_t task_cycles)
{
    const uint8_t own_slot = event->slot == mac_core.self_slot;
    const uint8_t opens_round = event->slot == 0U && first_slot_zero;

    /* Keep the RF switch at the round boundary. Arm slot zero TX before
     * clearing the new timestamp matrix or notifying the calculation task. */
    if (opens_round) set_antenna(antenna == 1 ? 2 : 1);
    if (own_slot && event->tx_allowed) {
        const uint32_t tx_seq = opens_round ? mac_core.write_seq : mac_core.write_seq - 1U;
        start_tx_on_slot(event, task_cycles, tx_seq);
    }

    if (event->slot == 0U) {
        thumac_diag.superframes++;
        feed_wdt_user();
        if (opens_round) tdma_core_begin_round(&mac_core, antenna);
        first_slot_zero = 1;
        if (mac_core.write_seq >= 4U &&
            mac_core.write_seq - 3U > first_complete_seq) {
            pending_center_seq = mac_core.write_seq - 3U;
            xTaskNotifyGive(calc_task);
        }
    }

    if (!own_slot) {
        start_rx_on_slot();
        return;
    }
    if (event->tx_allowed && sync_slot != mac_core.self_slot) check_reference_loss();
    /* The anchor discards the staging frame even if this TX was suppressed. */
    tdma_core_close_tx_slot(&mac_core);
}

static void handle_tx_done(const tdma_tx_event_t *event)
{
    tdma_round_t *round = &mac_core.rounds[event->round_seq % TDMA_MAC_RING];
    uint8_t self = mac_core.self_slot;
    if (round->seq == event->round_seq)
        round->stamp[self][self] = event->stamp & TDMA_MAC_TIMESTAMP_MASK;
    taskENTER_CRITICAL();
    if (transmitting && radio_operation == event->operation) {
        tx_channel->turn_off_tx(tx_channel);
        transmitting = 0;
        rx_busy = 0;
    }
    taskEXIT_CRITICAL();
    feed_wdt_user();
}

static void handle_rx_done(const tdma_rx_event_t *event)
{
    const tdma_packet_t *packet = &event->packet;
    uint8_t slot;
    if (radio_operation == event->operation) rx_busy = 0;
    if (!event->valid) return;
    slot = packet->head.slot_id;
    if (slot >= TDMA_MAC_NODES || slot == mac_core.self_slot ||
        packet->head.group_id != 0 || packet->head.frm_id != 0 ||
        packet->head.subfrm_id != 0) return;
    if (slot <= sync_slot) accept_reference(slot, event->stamp);
    tdma_core_record_rx(&mac_core, packet, event->stamp, event->phase);
}

static void matrix_write_u64(uint8_t *dst, uint64_t stamp)
{
    uint8_t byte;
    for (byte = 0; byte < 8; ++byte)
        dst[byte] = (uint8_t)(stamp >> (8U * byte));
}

static void report_matrix(uint32_t seq, uint8_t uwb_enabled)
{
    static uint8_t frame[TDMA_MATRIX_FRAME_SIZE];
    static uint8_t sequence;
    const tdma_round_t *round = &mac_core.rounds[seq % TDMA_MAC_RING];
    const volatile uint32_t *round_seq = &round->seq;
    const double utc = NAN; /* No UTC source in this firmware. */
    const uint16_t length = sizeof(frame) - 4U;
    uint16_t offset = 16U;
    uint16_t i;
    uint8_t row, col, checksum = 0;

    /* Both cadences sample both RX antennas. Leave room for UWB when enabled. */
    if (seq % 3U == 0U || (uwb_enabled && seq % 3U != 1U) ||
        *round_seq != seq || thuwb_platform_host_port.put == NULL) return;
    frame[0] = 0xEB;
    frame[1] = 0x90;
    frame[2] = (uint8_t)length;
    frame[3] = (uint8_t)(length >> 8U);
    memcpy(&frame[4], &utc, sizeof(utc));
    frame[12] = 1U; /* Anchor: this node also transmits. */
    frame[13] = mac_core.self_slot + 1U;
    frame[14] = 0U;
    frame[15] = TDMA_MAC_NODES;
    for (row = 0; row < TDMA_MAC_NODES; ++row) {
        for (col = 0; col < TDMA_MAC_NODES; ++col) {
            matrix_write_u64(&frame[offset], round->stamp[row][col]);
            offset += 8U;
        }
    }
    for (col = 0; col < TDMA_MAC_NODES; ++col) {
        matrix_write_u64(&frame[offset], round->local_rx[col]);
        offset += 8U;
    }
    if (*round_seq != seq) return;
    frame[offset++] = 0x3CU;
    frame[offset++] = 0U;
    frame[offset++] = sequence++;
    for (i = 2U; i < offset; ++i) checksum += frame[i];
    frame[offset] = checksum;
    thuwb_platform_host_port.put(sizeof(frame), frame);
}

static void report_results(uint32_t center_seq)
{
    uint8_t peer;
    tdma_peer_result_t result;
    const tdma_round_t *center = &mac_core.rounds[center_seq % TDMA_MAC_RING];
    if (center->seq != center_seq) return;
    /* Apply commands that update calibration without requiring a reboot. */
    mac_core.phase_cal_a = uwb_config.pdoa1 ? uwb_config.pdoa1 : PDOA_ADJ_1;
    mac_core.phase_cal_b = uwb_config.pdoa2 ? uwb_config.pdoa2 : PDOA_ADJ_2;
    /* THUMAC subtracts two rangeCoef ticks in its DS-TWR equation. */
    mac_core.range_bias_m = 2.0f * uwb_config.rangeCoef *
        (299792458.0f / 63897600000.0f);
    uwb_report_fillin_self_devid(SELECT_MSG_TYPE, mac_core.self_slot + 1U);
    uwb_report_fillin_framenum(SELECT_MSG_TYPE, (uint8_t)center_seq);
    for (peer = 0; peer < TDMA_MAC_NODES; ++peer) {
        int has_result;
        if (peer == mac_core.self_slot) continue;
        memset(&result, 0, sizeof(result));
        has_result = tdma_core_calculate(&mac_core, center_seq, peer, &result);
        if (!has_result && (center->stamp[peer][peer] == 0 || center->local_rx[peer] == 0))
            continue;
        if (result.range_valid) {
            uint16_t range_cm = result.range_m < 655.35f ?
                (uint16_t)(result.range_m * 100.0f) : 65535U;
            uwb_report_fillin_range(SELECT_MSG_TYPE, range_cm,
                mac_core.self_slot + 1U, peer + 1U);
        }
        if (result.angle_valid) {
            float azimuth = result.azimuth_deg;
            if (uwb_config.aoa[0] != 0 || uwb_config.aoa[90] != 0 ||
                uwb_config.aoa[180] != 0)
                azimuth = tdma_angle_wrap((float)rand_rgrsp_remap_azimuth(
                    result.azimuth_deg, (void *)&uwb_config));
            uwb_report_fillin_pdoa(SELECT_MSG_TYPE, result.phase_a, 1,
                mac_core.self_slot + 1U, peer + 1U);
            uwb_report_fillin_pdoa(SELECT_MSG_TYPE, result.phase_b, 2,
                mac_core.self_slot + 1U, peer + 1U);
            uwb_report_fillin_aoa(SELECT_MSG_TYPE, mac_core.self_slot + 1U,
                peer + 1U, (int16_t)azimuth, (int16_t)result.elevation_deg);
        }
        if (center->stamp[peer][peer] != 0 && center->local_rx[peer] != 0)
            uwb_report_fillin_stamps(SELECT_MSG_TYPE, center->stamp[peer][peer],
                center->local_rx[peer], mac_core.self_slot + 1U, peer + 1U);
        uwb_report_fillin_tdma_peer(mac_core.self_slot + 1U, peer + 1U, result.angle_valid);
    }
    uwb_report_mark_ready();
}

static void dispatch_pending_events(void)
{
    uint32_t task_cycles;
    tdma_slot_event_t slot;
    tdma_tx_event_t tx;
    tdma_rx_event_t rx;
    uint8_t have_slot, have_tx, have_rx;

    taskENTER_CRITICAL();
    task_cycles = DWT->CYCCNT;
    have_slot = slot_pending;
    have_tx = tx_pending;
    have_rx = rx_pending;
    if (have_slot) slot = slot_event;
    if (have_tx) tx = tx_event;
    if (have_rx) rx = rx_event;
    slot_pending = tx_pending = rx_pending = 0;
    taskEXIT_CRITICAL();

    /* application_demo/task_mac_loop dispatch order. */
    if (have_slot) handle_slot(&slot, task_cycles);
    if (have_tx) handle_tx_done(&tx);
    if (have_rx) handle_rx_done(&rx);
    if (have_slot && slot.reference_dw_elapsed != 0U) update_reference_clock(&slot);
}

void tdma_mac_task(void *arg)
{
    (void)arg;
    mac_task = xTaskGetCurrentTaskHandle();
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (cmd_ota_requested() || cmd_config_reset_requested()) {
            taskENTER_CRITICAL();
            if (tx_channel != NULL && rx_channel != NULL) clear_radio();
            taskEXIT_CRITICAL();
            vTaskSuspend(NULL);
        }

        dispatch_pending_events();
    }
}

void tdma_mac_request_stop(void)
{
    if (mac_task != NULL) xTaskNotifyGive(mac_task);
}

void tdma_calc_task(void *arg)
{
    uint8_t id;
    const uint32_t slot_us = cmd_tdma_slot_us();
    const uint8_t timing_enabled = thumac_task_timing_enabled;
    thumac_profile_sample_t init_start;
    (void)arg;
    if (uwb_config.id < 1 || uwb_config.id > (int)TDMA_MAC_NODES)
        vTaskSuspend(NULL);
    if (timing_enabled) init_start = thumac_profile_uwb_begin();
    id = (uint8_t)uwb_config.id;
    calc_task = xTaskGetCurrentTaskHandle();
    tdma_core_init(&mac_core, id - 1U);
    tdma_core_begin_round(&mac_core, 1);
    set_antenna(1);
    sync_slot = mac_core.self_slot;
    tx_channel = thuwb_chip.get_available_tx_channel();
    rx_channel = thuwb_chip.get_available_rx_channel();
    if (tx_channel == NULL || rx_channel == NULL) vTaskSuspend(NULL);
    thuwb_chip.set_tx_ok_cb(&tx_ok);
    thuwb_chip.set_rx_ok_cb(&rx_ok);
    thuwb_chip.set_rx_to_cb(&rx_timeout);
    thuwb_chip.set_rx_err_cb(&rx_error);
    wdt_init();
    /* DW3000 ticks per microsecond are exactly 319488 / 5. */
    slot_dw_ticks = (slot_us * 319488U + 2U) / 5U;
    nominal_half_slot_ticks = thuwb_platform_timer.us_to_tick(thuwb_platform_timer.private, slot_us) / 2U;
    timer_runs_at_16mhz = nominal_half_slot_ticks == slot_us * 8U;
    thuwb_platform_timer.clear(thuwb_platform_timer.private);
    set_half_slot_period(nominal_half_slot_ticks);
    thuwb_platform_timer.start(thuwb_platform_timer.private);
    if (timing_enabled) thumac_profile_uwb_end(&thumac_profile.uwb_init, init_start);
    for (;;) {
        uint32_t seq;
        uint8_t outputs;
        thumac_profile_sample_t calc_start;
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (cmd_ota_requested() || cmd_config_reset_requested())
            vTaskSuspend(NULL);
        seq = pending_center_seq;
        if (seq == 0 || seq <= last_reported_center) continue;
        last_reported_center = seq;
        outputs = thumac_uart_outputs;
        if (!(outputs & (THUMAC_UART_MATRIX | THUMAC_UART_UWB))) continue;
        if (timing_enabled) calc_start = thumac_profile_uwb_begin();
        if (outputs & THUMAC_UART_MATRIX) report_matrix(seq, outputs & THUMAC_UART_UWB);
        if (outputs & THUMAC_UART_UWB) report_results(seq);
        if (timing_enabled) thumac_profile_uwb_end(&thumac_profile.tdma_calc, calc_start);
    }
}
