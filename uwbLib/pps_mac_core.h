#ifndef PPS_MAC_CORE_H
#define PPS_MAC_CORE_H

#include <stdint.h>
#include <stddef.h>

#define PPS_MAC_NODES 16U
#define PPS_MAC_RING 6U
#define PPS_MAC_SLOT_US 2500U
#define PPS_MAC_ROUND_US (PPS_MAC_NODES * PPS_MAC_SLOT_US)
#define PPS_MAC_PREP_US 700U
#define PPS_MAC_TIMESTAMP_MASK ((1ULL << 40) - 1U)
#define PPS_MAC_PHASE_HALF 6434

/* PPS thmts_ranging_packet_t, with the RX list extended from 9 to 15 peers. */
#if defined(__GNUC__)
#define PPS_PACKED __attribute__((packed))
#else
#define PPS_PACKED
#pragma pack(1)
#endif
typedef struct PPS_PACKED {
    uint8_t slot_id;
    uint8_t subfrm_id;
    uint8_t frm_id;
    uint8_t group_id;
    uint64_t tx_stamp;
} pps_packet_head_t;
typedef struct PPS_PACKED { uint8_t stamp_array[6]; } pps_rx_stamp_t;
typedef struct PPS_PACKED {
    pps_packet_head_t head;
    uint64_t master_pps_time;
    uint16_t rx_stamp_bitmap;
    pps_rx_stamp_t rx_stamp_list[PPS_MAC_NODES - 1U];
    uint8_t user_data[266];
    uint32_t RSV;
} pps_packet_t;
#if !defined(__GNUC__)
#pragma pack()
#endif

typedef char pps_packet_size_is_382[(sizeof(pps_packet_t) == 382U) ? 1 : -1];
typedef char pps_packet_stamp_offset_is_12[(offsetof(pps_packet_t, master_pps_time) == 12U) ? 1 : -1];
typedef char pps_packet_data_offset_is_112[(offsetof(pps_packet_t, user_data) == 112U) ? 1 : -1];

typedef struct {
    uint32_t seq;
    uint8_t antenna;
    uint64_t stamp[PPS_MAC_NODES][PPS_MAC_NODES];
    uint64_t local_rx[PPS_MAC_NODES];
    int16_t phase[PPS_MAC_NODES];
    uint8_t phase_valid[PPS_MAC_NODES];
} pps_round_t;

typedef struct {
    pps_round_t rounds[PPS_MAC_RING];
    uint64_t pending_rx[PPS_MAC_NODES];
    uint32_t write_seq;
    uint8_t self_slot;
    float range_bias_m;
    int16_t phase_cal_a;
    int16_t phase_cal_b;
} pps_mac_core_t;

typedef struct {
    uint8_t range_valid;
    uint8_t angle_valid;
    uint8_t two_round_angle;
    float range_m;
    float azimuth_deg;
    float elevation_deg;
    int16_t phase_a;
    int16_t phase_b;
} pps_peer_result_t;

void pps_core_init(pps_mac_core_t *core, uint8_t self_slot);
pps_round_t *pps_core_begin_round(pps_mac_core_t *core, uint8_t antenna);
void pps_core_record_tx(pps_mac_core_t *core, uint64_t tx_stamp);
void pps_core_record_rx(pps_mac_core_t *core, const pps_packet_t *packet,
                        uint64_t rx_stamp, int16_t phase);
void pps_core_fill_packet(pps_mac_core_t *core, pps_packet_t *packet,
                          uint64_t tx_stamp);
int pps_core_calculate(const pps_mac_core_t *core, uint32_t center_seq,
                       uint8_t peer_slot, pps_peer_result_t *out);
int64_t pps_stamp_delta(uint64_t later, uint64_t earlier);
int16_t pps_phase_wrap(int32_t phase);
float pps_angle_wrap(float angle);

#endif
