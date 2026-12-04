#include "pps_mac_core.h"
#include <math.h>
#include <string.h>

#define PPS_TICKS_PER_SECOND 63897600000.0
#define PPS_LIGHT_M_PER_SECOND 299792458.0
#define PPS_PHASE_PERIOD (2 * PPS_MAC_PHASE_HALF)

static const uint8_t tof_indices[9][6] = {
    {1,3,4,2,5,7}, {1,3,8,6,9,11}, {5,7,8,6,9,11},
    {4,2,5,7,8,6}, {1,3,8,6,5,7}, {4,2,9,11,8,6},
    {1,3,4,2,9,11}, {9,11,4,2,5,7}, {8,6,1,3,4,2}
};

int64_t pps_stamp_delta(uint64_t later, uint64_t earlier)
{
    uint64_t diff = (later - earlier) & PPS_MAC_TIMESTAMP_MASK;
    if (diff >= (1ULL << 39)) return (int64_t)diff - (1LL << 40);
    return (int64_t)diff;
}

int16_t pps_phase_wrap(int32_t phase)
{
    while (phase > PPS_MAC_PHASE_HALF) phase -= PPS_PHASE_PERIOD;
    while (phase < -PPS_MAC_PHASE_HALF) phase += PPS_PHASE_PERIOD;
    return (int16_t)phase;
}

float pps_angle_wrap(float angle)
{
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

static uint64_t decode_stamp(const pps_rx_stamp_t *value)
{
    uint64_t stamp = 0;
    unsigned i;
    for (i = 0; i < 6; ++i) stamp |= (uint64_t)value->stamp_array[i] << (8U * i);
    return stamp & PPS_MAC_TIMESTAMP_MASK;
}

static void encode_stamp(pps_rx_stamp_t *value, uint64_t stamp)
{
    unsigned i;
    for (i = 0; i < 6; ++i) value->stamp_array[i] = (uint8_t)(stamp >> (8U * i));
}

void pps_core_init(pps_mac_core_t *core, uint8_t self_slot)
{
    if (core == NULL) return;
    memset(core, 0, sizeof(*core));
    core->self_slot = self_slot;
}

pps_round_t *pps_core_begin_round(pps_mac_core_t *core, uint8_t antenna)
{
    pps_round_t *round;
    if (core == NULL) return NULL;
    round = &core->rounds[core->write_seq % PPS_MAC_RING];
    memset(round, 0, sizeof(*round));
    round->seq = core->write_seq++;
    round->antenna = antenna;
    return round;
}

void pps_core_record_tx(pps_mac_core_t *core, uint64_t tx_stamp)
{
    pps_round_t *round;
    if (core == NULL || core->write_seq == 0 || core->self_slot >= PPS_MAC_NODES) return;
    round = &core->rounds[(core->write_seq - 1U) % PPS_MAC_RING];
    round->stamp[core->self_slot][core->self_slot] = tx_stamp & PPS_MAC_TIMESTAMP_MASK;
}

void pps_core_record_rx(pps_mac_core_t *core, const pps_packet_t *packet,
                        uint64_t rx_stamp, int16_t phase)
{
    pps_round_t *round;
    uint8_t peer, slot, index;
    if (core == NULL || packet == NULL || core->write_seq == 0) return;
    peer = packet->head.slot_id;
    if (peer >= PPS_MAC_NODES || peer == core->self_slot ||
        packet->head.group_id != 0 || packet->head.frm_id != 0 ||
        packet->head.subfrm_id != 0) return;
    round = &core->rounds[(core->write_seq - 1U) % PPS_MAC_RING];
    round->stamp[peer][peer] = packet->head.tx_stamp & PPS_MAC_TIMESTAMP_MASK;
    for (slot = 0, index = 0; slot < PPS_MAC_NODES; ++slot) {
        if (slot == peer) continue;
        round->stamp[peer][slot] = decode_stamp(&packet->rx_stamp_list[index++]);
    }
    round->stamp[core->self_slot][peer] = rx_stamp & PPS_MAC_TIMESTAMP_MASK;
    round->local_rx[peer] = rx_stamp & PPS_MAC_TIMESTAMP_MASK;
    core->pending_rx[peer] = rx_stamp & PPS_MAC_TIMESTAMP_MASK;
    round->phase[peer] = phase;
    round->phase_valid[peer] = phase != 0;
}

void pps_core_fill_packet(pps_mac_core_t *core, pps_packet_t *packet,
                          uint64_t tx_stamp)
{
    uint8_t slot, index;
    if (core == NULL || packet == NULL || core->write_seq == 0) return;
    memset(packet, 0, sizeof(*packet));
    packet->head.slot_id = core->self_slot;
    packet->head.tx_stamp = tx_stamp & PPS_MAC_TIMESTAMP_MASK;
    /* PPS keeps user_data, master_pps_time, bitmap and RSV zero here. */
    for (slot = 0, index = 0; slot < PPS_MAC_NODES; ++slot) {
        if (slot == core->self_slot) continue;
        encode_stamp(&packet->rx_stamp_list[index], core->pending_rx[slot]);
        ++index;
    }
}

static float candidate_range(const uint64_t ts[12], const uint8_t idx[6])
{
    int64_t round1, round2, reply1, reply2;
    double numerator, denominator, meters;
    unsigned i;
    for (i = 0; i < 6; ++i) if (ts[idx[i] - 1U] == 0) return -1.0f;
    round1 = pps_stamp_delta(ts[idx[3] - 1U], ts[idx[0] - 1U]);
    round2 = pps_stamp_delta(ts[idx[5] - 1U], ts[idx[2] - 1U]);
    reply1 = pps_stamp_delta(ts[idx[2] - 1U], ts[idx[1] - 1U]);
    reply2 = pps_stamp_delta(ts[idx[4] - 1U], ts[idx[3] - 1U]);
    denominator = (double)round1 + round2 + reply1 + reply2;
    if (denominator <= 0 || round1 <= 0 || round2 <= 0 || reply1 <= 0 || reply2 <= 0)
        return -1.0f;
    numerator = (double)round1 * round2 - (double)reply1 * reply2;
    meters = numerator / denominator * PPS_LIGHT_M_PER_SECOND / PPS_TICKS_PER_SECOND;
    return (meters > 0.1 && meters < 5000.0) ? (float)meters : -1.0f;
}

static int compute_range(const pps_mac_core_t *core, const pps_round_t *e0,
                         const pps_round_t *e1, const pps_round_t *e2,
                         uint8_t peer, float *out)
{
    uint8_t i = core->self_slot < peer ? core->self_slot : peer;
    uint8_t j = core->self_slot < peer ? peer : core->self_slot;
    uint8_t k, n = 0;
    uint64_t ts[12];
    float candidates[9], value;
    const pps_round_t *rounds[3] = {e0, e1, e2};
    for (k = 0; k < 3; ++k) {
        const pps_round_t *r = rounds[k];
        ts[4U*k] = r->stamp[i][i];
        ts[4U*k+1U] = r->stamp[i][j];
        ts[4U*k+2U] = r->stamp[j][i];
        ts[4U*k+3U] = r->stamp[j][j];
    }
    /* PPS shifts the timestamp that cannot fit in the earlier sender's packet. */
    if (i != core->self_slot) {
        ts[1] = ts[5]; ts[5] = ts[9]; ts[9] = 0;
    }
    for (k = 0; k < 9; ++k) {
        value = candidate_range(ts, tof_indices[k]);
        if (value == value && value > 0.0f && value < 5000.0f) {
            uint8_t m = n;
            while (m > 0 && candidates[m - 1U] > value) {
                candidates[m] = candidates[m - 1U];
                --m;
            }
            candidates[m] = value;
            ++n;
        }
    }
    if (n == 0) return 0;
    value = candidates[n / 2U] - core->range_bias_m;
    if (value <= 0.1f || value >= 5000.0f) return 0;
    *out = value;
    return 1;
}

static int compute_angle(const pps_mac_core_t *core, const pps_round_t *prev,
                         const pps_round_t *center, const pps_round_t *next,
                         uint8_t peer, pps_peer_result_t *out)
{
    const pps_round_t *outer = NULL;
    int16_t mid, phase_a, phase_b;
    double x, y, norm, fraction;
    if (!center->phase_valid[peer]) return 0;
    if (prev->phase_valid[peer] && prev->antenna != center->antenna) outer = prev;
    if (next->phase_valid[peer] && next->antenna != center->antenna) {
        if (outer != NULL) {
            int64_t full = pps_stamp_delta(next->local_rx[peer], prev->local_rx[peer]);
            int64_t part = pps_stamp_delta(center->local_rx[peer], prev->local_rx[peer]);
            fraction = full > 0 ? (double)part / full : 0.5;
            if (fraction < 0.0) fraction = 0.0;
            if (fraction > 1.0) fraction = 1.0;
            double interpolated = (double)prev->phase[peer] +
                fraction * pps_phase_wrap((int32_t)next->phase[peer] - prev->phase[peer]);
            mid = pps_phase_wrap((int32_t)(interpolated +
                (interpolated >= 0.0 ? 0.5 : -0.5)));
        } else { mid = next->phase[peer]; out->two_round_angle = 1; }
    } else if (outer != NULL) { mid = outer->phase[peer]; out->two_round_angle = 1; }
    else return 0;
    if (center->antenna == 1) {
        phase_a = pps_phase_wrap((int32_t)center->phase[peer] - core->phase_cal_a);
        phase_b = pps_phase_wrap((int32_t)mid - core->phase_cal_b);
    } else {
        phase_a = pps_phase_wrap((int32_t)mid - core->phase_cal_a);
        phase_b = pps_phase_wrap((int32_t)center->phase[peer] - core->phase_cal_b);
    }
    x = -0.477464 * (double)phase_a / PPS_MAC_PHASE_HALF * 3.141592653589793;
    y = (0.275664 * (double)phase_a - 0.551328 * (double)phase_b) /
        PPS_MAC_PHASE_HALF * 3.141592653589793;
    norm = sqrt(x*x + y*y);
    if (norm > 1.0) norm = 1.0;
    out->phase_a = phase_a;
    out->phase_b = phase_b;
    out->azimuth_deg = pps_angle_wrap((float)(-atan2(x, y) * 180.0 / 3.141592653589793));
    out->elevation_deg = (float)(acos(norm) * 180.0 / 3.141592653589793);
    return 1;
}

int pps_core_calculate(const pps_mac_core_t *core, uint32_t center_seq,
                       uint8_t peer_slot, pps_peer_result_t *out)
{
    const pps_round_t *prev, *center, *next;
    if (core == NULL || out == NULL || peer_slot >= PPS_MAC_NODES ||
        peer_slot == core->self_slot || center_seq == 0 ||
        center_seq + 1U >= core->write_seq ||
        core->write_seq - center_seq > PPS_MAC_RING - 1U) return 0;
    prev = &core->rounds[(center_seq - 1U) % PPS_MAC_RING];
    center = &core->rounds[center_seq % PPS_MAC_RING];
    next = &core->rounds[(center_seq + 1U) % PPS_MAC_RING];
    if (prev->seq != center_seq - 1U || center->seq != center_seq ||
        next->seq != center_seq + 1U) return 0;
    memset(out, 0, sizeof(*out));
    out->range_valid = compute_range(core, prev, center, next, peer_slot, &out->range_m);
    out->angle_valid = compute_angle(core, prev, center, next, peer_slot, out);
    return out->range_valid || out->angle_valid;
}
