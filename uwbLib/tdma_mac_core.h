#ifndef TDMA_MAC_CORE_H
#define TDMA_MAC_CORE_H

#include <stdint.h>
#include <stddef.h>

#define TDMA_MAC_NODES 16U
#define TDMA_MAC_RING 6U
#define TDMA_MAC_SLOT_US 2500U
#define TDMA_MAC_ROUND_US (TDMA_MAC_NODES * TDMA_MAC_SLOT_US)
#define TDMA_MAC_PREP_US 700U
#define TDMA_MAC_SLOT_TICKS 159744000ULL
#define TDMA_MAC_TIMESTAMP_MASK ((1ULL << 40) - 1U)
#define TDMA_MAC_PHASE_HALF 6434

/* TDMA thmts_ranging_packet_t, with the RX list extended from 9 to 15 peers. */
#if defined(__GNUC__)
#define TDMA_PACKED __attribute__((packed))
#else
#define TDMA_PACKED
#pragma pack(1)
#endif
typedef struct TDMA_PACKED {
    uint8_t slot_id;
    uint8_t subfrm_id;
    uint8_t frm_id;
    uint8_t group_id;
    uint64_t tx_stamp;
} tdma_packet_head_t;
typedef struct TDMA_PACKED { uint8_t stamp_array[6]; } tdma_rx_stamp_t;
typedef struct TDMA_PACKED {
    tdma_packet_head_t head;
    uint64_t reserved_sync_time;
    uint16_t rx_stamp_bitmap;
    tdma_rx_stamp_t rx_stamp_list[TDMA_MAC_NODES - 1U];
    uint8_t user_data[266];
    uint32_t RSV;
} tdma_packet_t;
#if !defined(__GNUC__)
#pragma pack()
#endif

typedef char tdma_packet_size_is_382[(sizeof(tdma_packet_t) == 382U) ? 1 : -1];
typedef char tdma_packet_stamp_offset_is_12[(offsetof(tdma_packet_t, reserved_sync_time) == 12U) ? 1 : -1];
typedef char tdma_packet_data_offset_is_112[(offsetof(tdma_packet_t, user_data) == 112U) ? 1 : -1];

typedef struct {
    uint32_t seq;
    uint8_t antenna;
    uint64_t stamp[TDMA_MAC_NODES][TDMA_MAC_NODES];
    uint64_t local_rx[TDMA_MAC_NODES];
    int16_t phase[TDMA_MAC_NODES];
    uint8_t phase_valid[TDMA_MAC_NODES];
} tdma_round_t;

typedef struct {
    tdma_round_t rounds[TDMA_MAC_RING];
    tdma_packet_t pending_tx;
    uint32_t write_seq;
    uint8_t self_slot;
    float range_bias_m;
    int16_t phase_cal_a;
    int16_t phase_cal_b;
} tdma_mac_core_t;

typedef struct {
    uint8_t range_valid;
    uint8_t angle_valid;
    uint8_t two_round_angle;
    float range_m;
    float azimuth_deg;
    float elevation_deg;
    int16_t phase_a;
    int16_t phase_b;
} tdma_peer_result_t;

void tdma_core_init(tdma_mac_core_t *core, uint8_t self_slot);
tdma_round_t *tdma_core_begin_round(tdma_mac_core_t *core, uint8_t antenna);
void tdma_core_record_tx(tdma_mac_core_t *core, uint64_t tx_stamp);
void tdma_core_close_tx_slot(tdma_mac_core_t *core);
void tdma_core_record_rx(tdma_mac_core_t *core, const tdma_packet_t *packet,
                        uint64_t rx_stamp, int16_t phase);
tdma_packet_t *tdma_core_prepare_tx(tdma_mac_core_t *core, uint64_t tx_stamp);
int tdma_core_calculate(const tdma_mac_core_t *core, uint32_t center_seq,
                       uint8_t peer_slot, tdma_peer_result_t *out);
int64_t tdma_stamp_delta(uint64_t later, uint64_t earlier);
int16_t tdma_phase_wrap(int32_t phase);
float tdma_angle_wrap(float angle);

#endif
