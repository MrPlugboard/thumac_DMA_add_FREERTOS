#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "pps_mac_core.h"

static void test_exchange(uint8_t self_slot)
{
    pps_mac_core_t a, b;
    pps_packet_t pa, pb;
    pps_peer_result_t result;
    uint32_t round;
    uint64_t tof_ticks = 2131; /* 9.994 m */
    pps_core_init(&a, 0);
    pps_core_init(&b, 1);
    for (round = 0; round < 4; ++round) {
        uint64_t t0 = UINT64_C(100000000) + (uint64_t)round *
            PPS_MAC_ROUND_US * UINT64_C(63898);
        uint64_t t1 = t0 + UINT64_C(159744000);
        pps_core_begin_round(&a, round % 2 ? 2 : 1);
        pps_core_begin_round(&b, round % 2 ? 2 : 1);
        pps_core_fill_packet(&a, &pa, t0);
        pps_core_record_tx(&a, t0);
        pps_core_record_rx(&b, &pa, t0 + tof_ticks,
                           round == 0 ? 6400 : round == 2 ? -6400 : -6000);
        pps_core_fill_packet(&b, &pb, t1);
        pps_core_record_tx(&b, t1);
        pps_core_record_rx(&a, &pb, t1 + tof_ticks,
                           round == 0 ? 6400 : round == 2 ? -6400 : -6000);
        if (round == 3) {
            pps_mac_core_t *core = self_slot ? &b : &a;
            uint8_t peer = self_slot ? 0 : 1;
            assert(pps_core_calculate(core, 1, peer, &result));
            assert(result.range_valid);
            assert(fabsf(result.range_m - 9.994f) < 0.1f);
            assert(result.angle_valid);
            assert(abs(result.phase_a) > 6000);
        }
    }
}

static void test_fallback_and_wrap(void)
{
    pps_mac_core_t core;
    pps_peer_result_t result;
    pps_core_init(&core, 0);
    pps_core_begin_round(&core, 1);
    core.rounds[0].phase_valid[1] = 1;
    core.rounds[0].phase[1] = 6400;
    core.rounds[0].local_rx[1] = 100000;
    pps_core_begin_round(&core, 2);
    core.rounds[1].phase_valid[1] = 1;
    core.rounds[1].phase[1] = -6000;
    core.rounds[1].local_rx[1] = 200000;
    pps_core_begin_round(&core, 1);
    core.rounds[2].phase_valid[1] = 1;
    core.rounds[2].phase[1] = -6400;
    core.rounds[2].local_rx[1] = 300000;
    pps_core_begin_round(&core, 2);
    assert(pps_core_calculate(&core, 1, 1, &result));
    assert(result.angle_valid && !result.two_round_angle);
    assert(abs(result.phase_a) > 6000);
    core.rounds[2].phase_valid[1] = 0;
    assert(pps_core_calculate(&core, 1, 1, &result));
    assert(result.angle_valid && result.two_round_angle);
    core.rounds[1].phase_valid[1] = 0;
    assert(!pps_core_calculate(&core, 1, 1, &result));
    assert(pps_stamp_delta(5, PPS_MAC_TIMESTAMP_MASK - 4) == 10);
    assert(pps_angle_wrap(181.0f) == -179.0f);
}

static void test_packet_and_deferred_stamp(void)
{
    pps_mac_core_t core;
    pps_packet_t received, outgoing;
    uint64_t decoded = 0;
    unsigned i;
    assert(offsetof(pps_packet_t, master_pps_time) == 12);
    assert(offsetof(pps_packet_t, rx_stamp_bitmap) == 20);
    assert(offsetof(pps_packet_t, rx_stamp_list) == 22);
    assert(offsetof(pps_packet_t, user_data) == 112);
    assert(offsetof(pps_packet_t, RSV) == 378);
    pps_core_init(&core, 0);
    pps_core_begin_round(&core, 1);
    memset(&received, 0, sizeof(received));
    received.head.slot_id = 15;
    received.head.tx_stamp = 123456;
    pps_core_record_rx(&core, &received, 123999, 100);
    pps_core_begin_round(&core, 2);
    pps_core_fill_packet(&core, &outgoing, 900000);
    assert(outgoing.head.slot_id == 0);
    assert(outgoing.head.tx_stamp == 900000);
    for (i = 0; i < 6; ++i)
        decoded |= (uint64_t)outgoing.rx_stamp_list[14].stamp_array[i] << (i * 8U);
    assert(decoded == 123999);
    assert(outgoing.rx_stamp_bitmap == 0 && outgoing.master_pps_time == 0);
    for (i = 0; i < sizeof(outgoing.user_data); ++i) assert(outgoing.user_data[i] == 0);
}

int main(void)
{
    assert(sizeof(pps_packet_t) == 382);
    test_exchange(0);
    test_exchange(1);
    test_fallback_and_wrap();
    test_packet_and_deferred_stamp();
    puts("pps_mac_core: ok");
    return 0;
}
