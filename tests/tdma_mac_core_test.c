#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "tdma_mac_core.h"

static void test_exchange(uint8_t self_slot)
{
    tdma_mac_core_t a, b;
    tdma_packet_t pa, pb;
    tdma_peer_result_t result;
    uint32_t round;
    uint64_t tof_ticks = 2131; /* 9.994 m */
    tdma_core_init(&a, 0);
    tdma_core_init(&b, 1);
    for (round = 0; round < 4; ++round) {
        uint64_t t0 = UINT64_C(100000000) + (uint64_t)round *
            TDMA_MAC_ROUND_US * UINT64_C(63898);
        uint64_t t1 = t0 + UINT64_C(159744000);
        tdma_core_begin_round(&a, round % 2 ? 2 : 1);
        tdma_core_begin_round(&b, round % 2 ? 2 : 1);
        pa = *tdma_core_prepare_tx(&a, t0);
        tdma_core_close_tx_slot(&a);
        tdma_core_record_tx(&a, t0);
        tdma_core_record_rx(&b, &pa, t0 + tof_ticks,
                           round == 0 ? 6400 : round == 2 ? -6400 : -6000);
        pb = *tdma_core_prepare_tx(&b, t1);
        tdma_core_close_tx_slot(&b);
        tdma_core_record_tx(&b, t1);
        tdma_core_record_rx(&a, &pb, t1 + tof_ticks,
                           round == 0 ? 6400 : round == 2 ? -6400 : -6000);
        if (round == 3) {
            tdma_mac_core_t *core = self_slot ? &b : &a;
            uint8_t peer = self_slot ? 0 : 1;
            assert(tdma_core_calculate(core, 1, peer, &result));
            assert(result.range_valid);
            assert(fabsf(result.range_m - 9.994f) < 0.1f);
            assert(result.angle_valid);
            assert(abs(result.phase_a) > 6000);
        }
    }
}

static void test_fallback_and_wrap(void)
{
    tdma_mac_core_t core;
    tdma_peer_result_t result;
    tdma_core_init(&core, 0);
    tdma_core_begin_round(&core, 1);
    core.rounds[0].phase_valid[1] = 1;
    core.rounds[0].phase[1] = 6400;
    core.rounds[0].local_rx[1] = 100000;
    tdma_core_begin_round(&core, 2);
    core.rounds[1].phase_valid[1] = 1;
    core.rounds[1].phase[1] = -6000;
    core.rounds[1].local_rx[1] = 200000;
    tdma_core_begin_round(&core, 1);
    core.rounds[2].phase_valid[1] = 1;
    core.rounds[2].phase[1] = -6400;
    core.rounds[2].local_rx[1] = 300000;
    tdma_core_begin_round(&core, 2);
    assert(tdma_core_calculate(&core, 1, 1, &result));
    assert(result.angle_valid && !result.two_round_angle);
    assert(abs(result.phase_a) > 6000);
    core.rounds[2].phase_valid[1] = 0;
    assert(tdma_core_calculate(&core, 1, 1, &result));
    assert(result.angle_valid && result.two_round_angle);
    core.rounds[1].phase_valid[1] = 0;
    assert(!tdma_core_calculate(&core, 1, 1, &result));
    assert(tdma_stamp_delta(5, TDMA_MAC_TIMESTAMP_MASK - 4) == 10);
    assert(tdma_angle_wrap(181.0f) == -179.0f);
}

static void test_packet_and_deferred_stamp(void)
{
    tdma_mac_core_t core;
    tdma_packet_t received, outgoing;
    uint64_t decoded = 0;
    unsigned i;
    assert(offsetof(tdma_packet_t, reserved_sync_time) == 12);
    assert(offsetof(tdma_packet_t, rx_stamp_bitmap) == 20);
    assert(offsetof(tdma_packet_t, rx_stamp_list) == 22);
    assert(offsetof(tdma_packet_t, user_data) == 112);
    assert(offsetof(tdma_packet_t, RSV) == 378);
    tdma_core_init(&core, 0);
    tdma_core_begin_round(&core, 1);
    memset(&received, 0, sizeof(received));
    received.head.slot_id = 15;
    received.head.tx_stamp = 123456;
    tdma_core_record_rx(&core, &received, 123999, 100);
    tdma_core_begin_round(&core, 2);
    const uint64_t target = 123456 + TDMA_MAC_SLOT_TICKS;
    outgoing = *tdma_core_prepare_tx(&core, target);
    assert(outgoing.head.slot_id == 0);
    assert(outgoing.head.tx_stamp == target);
    for (i = 0; i < 6; ++i)
        decoded |= (uint64_t)outgoing.rx_stamp_list[14].stamp_array[i] << (i * 8U);
    assert(decoded == 123999);
    tdma_core_close_tx_slot(&core);
    tdma_core_record_rx(&core, &received, 123999 + TDMA_MAC_NODES * TDMA_MAC_SLOT_TICKS, 100);
    /* A suppressed own slot closes the staging window without arming TX. */
    tdma_core_close_tx_slot(&core);
    outgoing = *tdma_core_prepare_tx(&core, target + 2U * TDMA_MAC_NODES * TDMA_MAC_SLOT_TICKS);
    for (i = 0; i < 6; ++i) assert(outgoing.rx_stamp_list[14].stamp_array[i] == 0);
    assert(outgoing.rx_stamp_bitmap == 0 && outgoing.reserved_sync_time == 0);
    for (i = 0; i < sizeof(outgoing.user_data); ++i) assert(outgoing.user_data[i] == 0);
}

static void test_six_nodes(void)
{
    const uint8_t slots[] = {1, 2, 6, 7, 10, 14};
    tdma_mac_core_t nodes[6];
    tdma_packet_t packet;
    tdma_peer_result_t result;
    unsigned round, sender, receiver;
    for (sender = 0; sender < 6; ++sender)
        tdma_core_init(&nodes[sender], slots[sender]);
    for (round = 0; round < 5; ++round) {
        for (sender = 0; sender < 6; ++sender)
            tdma_core_begin_round(&nodes[sender], 1U + round % 2U);
        for (sender = 0; sender < 6; ++sender) {
            uint64_t tx = (TDMA_MAC_TIMESTAMP_MASK - 3000000000ULL +
                (round * TDMA_MAC_NODES + slots[sender]) * TDMA_MAC_SLOT_TICKS) &
                TDMA_MAC_TIMESTAMP_MASK;
            packet = *tdma_core_prepare_tx(&nodes[sender], tx);
            tdma_core_close_tx_slot(&nodes[sender]);
            tdma_core_record_tx(&nodes[sender], tx);
            for (receiver = 0; receiver < 6; ++receiver)
                if (receiver != sender)
                    tdma_core_record_rx(&nodes[receiver], &packet, tx + 2131U, 0);
        }
    }
    for (receiver = 0; receiver < 6; ++receiver) {
        for (sender = 0; sender < 6; ++sender) {
            if (sender == receiver) continue;
            assert(tdma_core_calculate(&nodes[receiver], 2, slots[sender], &result));
            assert(result.range_valid && result.angle_valid);
            assert(fabsf(result.range_m - 9.994f) < 0.01f);
        }
    }
}

int main(void)
{
    assert(sizeof(tdma_packet_t) == 382);
    test_six_nodes();
    test_exchange(0);
    test_exchange(1);
    test_fallback_and_wrap();
    test_packet_and_deferred_stamp();
    puts("tdma_mac_core: ok");
    return 0;
}
