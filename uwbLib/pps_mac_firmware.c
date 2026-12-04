#include "pps_mac_firmware.h"
#include "pps_mac_core.h"

#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "common.h"
#include "exti.h"
#include "cmd_task.h"
#include "rand_rgrsp_aoa_meas.h"
#include "uwb_report.h"
#include "thuwb_chip.h"
#include "thumac_diag.h"

#if ENABLE_TASK_TIMING
#include "thumac_profile.h"
#endif

#define PPS_TICKS_PER_US 63897.6
#define PPS_SLOT_TICKS 159744000ULL
#define PPS_PREP_TICKS 44728320ULL
#define PPS_MIN_TX_LEAD_US 200U
#define PPS_MAX_TX_LEAD_US 1000U
#define PPS_SYNC_LOSS_ROUNDS 10U
#define PPS_SYNC_LOCK_US 50U
#define PPS_ROOT_REBASE_US 100U

extern thuwb_chip_t thuwb_chip;
extern thuwb_platform_timer_t thuwb_platform_timer;
extern thuwb_platform_host_port_t thuwb_platform_host_port;
void wdt_init(void);
void feed_wdt_user(void);

static pps_mac_core_t mac_core;
static pps_packet_t tx_packet;
static pps_packet_t rx_packet;
static thuwb_chip_tx_channel_t *tx_channel;
static thuwb_chip_rx_channel_t *rx_channel;
static TaskHandle_t calc_task;
static uint64_t slot_target;
static volatile uint32_t pending_center_seq;
static uint32_t last_reported_center;
static uint32_t last_sync_round;
static uint32_t first_complete_seq;
static uint64_t next_tx_stamp;
static uint64_t last_sync_rx_stamp;
static uint16_t listen_slots;
static uint8_t current_slot;
static uint8_t sync_slot;
static uint8_t sync_seen;
static uint8_t sync_locked;
static uint8_t have_next_tx_stamp;
static uint8_t have_last_sync_rx_stamp;
static uint8_t antenna;
static uint8_t first_slot_zero;
static uint8_t transmitting;
static volatile uint8_t output_format = PPS_OUTPUT_FORMAT;

int pps_mac_set_output_format(uint8_t format)
{
    if (format > PPS_OUTPUT_CSV) return 0;
    output_format = format;
    return 1;
}

uint8_t pps_mac_get_output_format(void)
{
    return output_format;
}

static void rx_again(void)
{
    if (transmitting) return;
    rx_channel->turn_off_rx(rx_channel);
    if (rx_channel->turn_on_rx(rx_channel) == THUWB_CHIP_SUCCESS) {
        rx_channel->set_preamble_timeout(rx_channel, 0);
        rx_channel->start_rx(rx_channel, THUWB_CHIP_START_RX_IMMEDIATE);
    }
}

static void set_antenna(uint8_t value)
{
    if (value == 1) { VC1_H; VC2_L; }
    else { VC1_L; VC2_H; }
    antenna = value;
}

static int resync_timer(uint64_t rx_stamp, uint8_t packet_slot)
{
    int64_t now = 0;
    int64_t remaining;
    uint32_t delay_us;
    uint64_t next_target = (rx_stamp + PPS_SLOT_TICKS) & PPS_MAC_TIMESTAMP_MASK;
    thuwb_chip.get_systime(&now);
    remaining = pps_stamp_delta((next_target - PPS_PREP_TICKS) & PPS_MAC_TIMESTAMP_MASK,
                                (uint64_t)now);
    if (remaining < (int64_t)(PPS_TICKS_PER_US * 200.0) ||
        remaining > (int64_t)(PPS_TICKS_PER_US * 1800.0)) return 0;
    delay_us = (uint32_t)((double)remaining / PPS_TICKS_PER_US);
    thuwb_platform_timer.pause(thuwb_platform_timer.private);
    thuwb_platform_timer.clear(thuwb_platform_timer.private);
    thuwb_platform_timer.setup(thuwb_platform_timer.private, 0,
        thuwb_platform_timer.us_to_tick(thuwb_platform_timer.private, delay_us));
    slot_target = next_target;
    current_slot = (packet_slot + 1U) % PPS_MAC_NODES;
    thuwb_platform_timer.resume(thuwb_platform_timer.private);
    return 1;
}

static void rx_ok(void *data)
{
    uint32_t len = 0;
    int64_t rx_stamp = 0;
    int32_t raw_phase = 0;
    uint8_t slot;
    (void)data;
    if (rx_channel->get_rx_length(rx_channel, &len) != THUWB_CHIP_SUCCESS ||
        len != sizeof(rx_packet)) { rx_again(); return; }
    if (rx_channel->get_rx_data(rx_channel, (uint8_t *)&rx_packet, len, 0) != THUWB_CHIP_SUCCESS ||
        rx_channel->get_rx_stamp(rx_channel, &rx_stamp) != THUWB_CHIP_SUCCESS) {
        rx_again(); return;
    }
    slot = rx_packet.head.slot_id;
    if (slot >= PPS_MAC_NODES || slot == mac_core.self_slot ||
        rx_packet.head.group_id != 0 || rx_packet.head.frm_id != 0 ||
        rx_packet.head.subfrm_id != 0) { rx_again(); return; }
    rx_channel->get_rx_pdoa(rx_channel, &raw_phase);
    pps_core_record_rx(&mac_core, &rx_packet, (uint64_t)rx_stamp, (int16_t)raw_phase);
    if (slot < sync_slot && slot < mac_core.self_slot) {
        sync_slot = slot;
        sync_seen = 0;
        sync_locked = 0;
        have_next_tx_stamp = 0;
        have_last_sync_rx_stamp = 0;
        first_complete_seq = mac_core.write_seq;
        memset(mac_core.pending_rx, 0, sizeof(mac_core.pending_rx));
    }
    if (slot == sync_slot && slot < mac_core.self_slot) {
        if (have_last_sync_rx_stamp &&
            pps_stamp_delta((uint64_t)rx_stamp, last_sync_rx_stamp) <= 0) {
            rx_again();
            return;
        }
        if (!sync_seen) {
            if (!resync_timer((uint64_t)rx_stamp, slot)) {
                rx_again();
                return;
            }
            first_slot_zero = 1;
            first_complete_seq = mac_core.write_seq;
            memset(mac_core.pending_rx, 0, sizeof(mac_core.pending_rx));
        }
        next_tx_stamp = ((uint64_t)rx_stamp +
            (uint64_t)(mac_core.self_slot - slot) * PPS_SLOT_TICKS) &
            PPS_MAC_TIMESTAMP_MASK;
        have_next_tx_stamp = 1;
        last_sync_rx_stamp = (uint64_t)rx_stamp & PPS_MAC_TIMESTAMP_MASK;
        have_last_sync_rx_stamp = 1;
        sync_seen = 1;
        last_sync_round = mac_core.write_seq;
    }
    rx_again();
}

static void tx_ok(void *data)
{
    int64_t actual_stamp = 0;
    (void)data;
    tx_channel->get_tx_stamp(tx_channel, &actual_stamp);
    thumac_diag.tx_ok++;
    pps_core_record_tx(&mac_core, (uint64_t)actual_stamp);
    tx_channel->turn_off_tx(tx_channel);
    transmitting = 0;
    rx_again();
    feed_wdt_user();
}

static void rx_timeout(void *data)
{
    (void)data;
    thumac_diag.rx_timeouts++;
    rx_again();
}

static void rx_error(void *data)
{
    (void)data;
    thumac_diag.rx_errors++;
    rx_again();
}

static void prepare_tx(void)
{
    int64_t now = 0;
    int64_t sync_error;
    int64_t lead;
    uint64_t target = slot_target & ~511ULL;
    if (mac_core.self_slot != sync_slot && !sync_seen) return;
    if (listen_slots < 2U * PPS_MAC_NODES) return;
    thuwb_chip.get_systime(&now);
    if (sync_slot == mac_core.self_slot) {
        sync_error = pps_stamp_delta(target, (uint64_t)now + PPS_PREP_TICKS);
        if (sync_error > (int64_t)(PPS_ROOT_REBASE_US * PPS_TICKS_PER_US) ||
            sync_error < -(int64_t)(PPS_ROOT_REBASE_US * PPS_TICKS_PER_US)) {
            target = ((uint64_t)now + PPS_PREP_TICKS) & PPS_MAC_TIMESTAMP_MASK & ~511ULL;
            slot_target = target;
        }
        sync_locked = 1;
    } else {
        double correction_us;
        int32_t next_interval_us;
        if (!have_next_tx_stamp) return;
        target = next_tx_stamp & ~511ULL;
        sync_error = pps_stamp_delta(target, (uint64_t)now + PPS_PREP_TICKS);
        correction_us = (double)sync_error * 0.7 / PPS_TICKS_PER_US;
        if (correction_us < -(double)(PPS_MAC_SLOT_US / 2U))
            correction_us = -(double)(PPS_MAC_SLOT_US / 2U);
        if (correction_us > (double)(PPS_MAC_SLOT_US / 2U))
            correction_us = (double)(PPS_MAC_SLOT_US / 2U);
        next_interval_us = (int32_t)PPS_MAC_SLOT_US + (int32_t)correction_us;
        thuwb_platform_timer.setup(thuwb_platform_timer.private, 0,
            thuwb_platform_timer.us_to_tick(thuwb_platform_timer.private,
                                            (uint32_t)next_interval_us));
        slot_target = target;
        next_tx_stamp = (next_tx_stamp + (uint64_t)PPS_MAC_NODES *
            PPS_SLOT_TICKS) & PPS_MAC_TIMESTAMP_MASK;
        sync_locked = sync_error > -(int64_t)(PPS_SYNC_LOCK_US * PPS_TICKS_PER_US) &&
            sync_error < (int64_t)(PPS_SYNC_LOCK_US * PPS_TICKS_PER_US);
        if (!sync_locked) return;
    }
    lead = pps_stamp_delta(target, (uint64_t)now);
    if (lead < (int64_t)(PPS_MIN_TX_LEAD_US * PPS_TICKS_PER_US) ||
        lead > (int64_t)(PPS_MAX_TX_LEAD_US * PPS_TICKS_PER_US)) return;
    if (thuwb_chip.check_status(THUWB_CHIP_STATUS_RX_SUCCESS |
        THUWB_CHIP_STATUS_RX_PHR_ERR | THUWB_CHIP_STATUS_RX_PSDU_ERR)) return;
    rx_channel->stop_rx(rx_channel);
    rx_channel->turn_off_rx(rx_channel);
    pps_core_fill_packet(&mac_core, &tx_packet, target);
    thumac_diag.timer_tx_attempts++;
    if (tx_channel->set_tx_data(tx_channel, (uint8_t *)&tx_packet,
        sizeof(tx_packet), 0) != THUWB_CHIP_SUCCESS ||
        tx_channel->set_delayed_tx_time(tx_channel, (uint32_t)(target >> 8U) & ~1U) != THUWB_CHIP_SUCCESS ||
        tx_channel->set_tx_length(tx_channel, sizeof(tx_packet)) != THUWB_CHIP_SUCCESS ||
        tx_channel->turn_on_tx(tx_channel) != THUWB_CHIP_SUCCESS ||
        tx_channel->start_tx(tx_channel, THUWB_CHIP_START_TX_DELAYED) != THUWB_CHIP_SUCCESS) {
        tx_channel->turn_off_tx(tx_channel);
        thumac_diag.timer_tx_failures++;
        pps_core_record_tx(&mac_core, 0);
        rx_again();
        return;
    }
    memset(mac_core.pending_rx, 0, sizeof(mac_core.pending_rx));
    pps_core_record_tx(&mac_core, target);
    transmitting = 1;
}

void pps_mac_timer_cb(void *handler, thuwb_platform_timer_event_t event, void *context)
{
    int64_t now = 0;
    BaseType_t wake = pdFALSE;
    (void)handler;
    (void)context;
    if (event != TIMER_CHANNEL0_MATCH) return;
    thumac_diag.timer0_events++;
    if (cmd_ota_requested()) {
        thuwb_platform_timer.pause(thuwb_platform_timer.private);
        if (calc_task != NULL) vTaskNotifyGiveFromISR(calc_task, &wake);
        portYIELD_FROM_ISR(wake);
        return;
    }
    thuwb_platform_timer.clear(thuwb_platform_timer.private);
    thuwb_platform_timer.setup(thuwb_platform_timer.private, 0,
        thuwb_platform_timer.us_to_tick(thuwb_platform_timer.private, PPS_MAC_SLOT_US));
    if (slot_target == 0) {
        thuwb_chip.get_systime(&now);
        slot_target = ((uint64_t)now + PPS_PREP_TICKS) & PPS_MAC_TIMESTAMP_MASK & ~511ULL;
    }
    if (current_slot == 0) {
        thumac_diag.superframes++;
        feed_wdt_user();
        if (first_slot_zero) {
            set_antenna(antenna == 1 ? 2 : 1);
            pps_core_begin_round(&mac_core, antenna);
        } else first_slot_zero = 1;
        if (mac_core.write_seq >= 4U &&
            mac_core.write_seq - 3U > first_complete_seq) {
            pending_center_seq = mac_core.write_seq - 3U;
            if (calc_task != NULL) vTaskNotifyGiveFromISR(calc_task, &wake);
        }
        if (sync_seen && mac_core.write_seq - last_sync_round > PPS_SYNC_LOSS_ROUNDS) {
            sync_seen = 0;
            sync_locked = 0;
            have_next_tx_stamp = 0;
            have_last_sync_rx_stamp = 0;
            sync_slot = mac_core.self_slot;
            listen_slots = 0;
            first_complete_seq = mac_core.write_seq;
            memset(mac_core.pending_rx, 0, sizeof(mac_core.pending_rx));
        }
    }
    if (listen_slots < 2U * PPS_MAC_NODES) ++listen_slots;
    if (current_slot == mac_core.self_slot) prepare_tx();
    slot_target = (slot_target + PPS_SLOT_TICKS) & PPS_MAC_TIMESTAMP_MASK;
    current_slot = (current_slot + 1U) % PPS_MAC_NODES;
    portYIELD_FROM_ISR(wake);
}

static void report_results(uint32_t center_seq)
{
    uint8_t peer;
    pps_peer_result_t result;
    const pps_round_t *center = &mac_core.rounds[center_seq % PPS_MAC_RING];
    if (center->seq != center_seq) return;
    /* Apply commands that update calibration without requiring a reboot. */
    mac_core.phase_cal_a = uwb_config.pdoa1 ? uwb_config.pdoa1 : PDOA_ADJ_1;
    mac_core.phase_cal_b = uwb_config.pdoa2 ? uwb_config.pdoa2 : PDOA_ADJ_2;
    /* THUMAC subtracts two rangeCoef ticks in its DS-TWR equation. */
    mac_core.range_bias_m = 2.0f * uwb_config.rangeCoef *
        (299792458.0f / 63897600000.0f);
    if (output_format == PPS_OUTPUT_LEGACY) {
        uwb_report_fillin_self_devid(SELECT_MSG_TYPE, mac_core.self_slot + 1U);
        uwb_report_fillin_framenum(SELECT_MSG_TYPE, (uint8_t)center_seq);
    }
    for (peer = 0; peer < PPS_MAC_NODES; ++peer) {
        int has_result;
        if (peer == mac_core.self_slot) continue;
        memset(&result, 0, sizeof(result));
        has_result = pps_core_calculate(&mac_core, center_seq, peer, &result);
        if (!has_result && (output_format != PPS_OUTPUT_LEGACY ||
            center->stamp[peer][peer] == 0 || center->local_rx[peer] == 0))
            continue;
        if (output_format == PPS_OUTPUT_LEGACY) {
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
                azimuth = pps_angle_wrap((float)rand_rgrsp_remap_azimuth(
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
        } else if (output_format == PPS_OUTPUT_CSV && resswitch &&
                   thuwb_platform_host_port.put != NULL) {
            char line[96];
            float azimuth = result.angle_valid ? result.azimuth_deg : 0.0f;
            if (result.angle_valid && (uwb_config.aoa[0] != 0 ||
                uwb_config.aoa[90] != 0 || uwb_config.aoa[180] != 0))
                azimuth = pps_angle_wrap((float)rand_rgrsp_remap_azimuth(
                    azimuth, (void *)&uwb_config));
            int len = snprintf(line, sizeof(line), "PPS,%lu,%u,%u,%ld,%ld,%ld\n",
                (unsigned long)center_seq, (unsigned)(mac_core.self_slot + 1U),
                (unsigned)(peer + 1U),
                (long)(result.range_valid ? result.range_m * 1000.0f : 0.0f),
                (long)(azimuth * 100.0f),
                (long)(result.angle_valid ? result.elevation_deg * 100.0f : 0.0f));
            if (len > 0 && len < (int)sizeof(line))
                thuwb_platform_host_port.put((uint32_t)len, (uint8_t *)line);
        }
    }
    if (output_format == PPS_OUTPUT_LEGACY) uwb_report_mark_ready();
}

void pps_mac_task(void *arg)
{
    uint8_t id;
#if ENABLE_TASK_TIMING
    thumac_profile_sample_t init_start;
#endif
    (void)arg;
    if (uwb_config.id < 1 || uwb_config.id > PPS_MAC_NODES)
        vTaskSuspend(NULL);
#if ENABLE_TASK_TIMING
    init_start = thumac_profile_uwb_begin();
#endif
    id = (uint8_t)uwb_config.id;
    calc_task = xTaskGetCurrentTaskHandle();
    pps_core_init(&mac_core, id - 1U);
    pps_core_begin_round(&mac_core, 1);
    set_antenna(1);
    sync_slot = mac_core.self_slot;
    tx_channel = thuwb_chip.get_available_tx_channel();
    rx_channel = thuwb_chip.get_available_rx_channel();
    if (tx_channel == NULL || rx_channel == NULL) vTaskSuspend(NULL);
    thuwb_chip.set_tx_ok_cb(&tx_ok);
    thuwb_chip.set_rx_ok_cb(&rx_ok);
    thuwb_chip.set_rx_to_cb(&rx_timeout);
    thuwb_chip.set_rx_err_cb(&rx_error);
    rx_again();
    wdt_init();
    thuwb_platform_timer.clear(thuwb_platform_timer.private);
    thuwb_platform_timer.setup(thuwb_platform_timer.private, 0,
        thuwb_platform_timer.us_to_tick(thuwb_platform_timer.private,
                                        PPS_MAC_SLOT_US - PPS_MAC_PREP_US));
    thuwb_platform_timer.start(thuwb_platform_timer.private);
#if ENABLE_TASK_TIMING
    thumac_profile_uwb_end(&thumac_profile.uwb_init, init_start);
#endif
    for (;;) {
        uint32_t seq;
#if ENABLE_TASK_TIMING
        thumac_profile_sample_t calc_start;
#endif
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (cmd_ota_requested()) {
            thuwb_platform_timer.pause(thuwb_platform_timer.private);
            if (transmitting) tx_channel->turn_off_tx(tx_channel);
            else {
                rx_channel->stop_rx(rx_channel);
                rx_channel->turn_off_rx(rx_channel);
            }
            vTaskSuspend(NULL);
        }
        seq = pending_center_seq;
        if (seq == 0 || seq <= last_reported_center) continue;
        last_reported_center = seq;
#if ENABLE_TASK_TIMING
        calc_start = thumac_profile_uwb_begin();
#endif
        report_results(seq);
#if ENABLE_TASK_TIMING
        thumac_profile_uwb_end(&thumac_profile.pps_calc, calc_start);
#endif
    }
}
