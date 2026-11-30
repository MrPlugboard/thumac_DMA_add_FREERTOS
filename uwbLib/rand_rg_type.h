#ifndef _RAND_RG_TYPE
#define _RAND_RG_TYPE

#include "common.h"

#define RAND_RG_FRAME_CONTENT_LEN       25
#define RAND_RG_FRAME_DUR_US            2000
#define RAND_RG_SLOT_NUM                5

#define RAND_RG_NODE_STATE_IN_TX_MASK       0x01
#define RAND_RG_NODE_STATE_IN_CAPTURE_MASK  0x02
#define RAND_RG_NODE_STATE_NEED_TX_MASK     0x04

typedef uint8 rand_rg_dev_id_t;
typedef uint8 rand_rg_frame_info_t;
typedef uint8 rand_rg_node_state_t;

#pragma pack(1)
typedef struct 
{
    rand_rg_dev_id_t dev_id;
    rand_rg_frame_info_t frame_info;
    uint8 frame_content[ RAND_RG_FRAME_CONTENT_LEN ];
} RandRgFrame, *RandRgFramePtr;
#pragma pack()

typedef struct
{
    rand_rg_dev_id_t dev_id;
    int64 curr_spfrm_stamp;
    RandRgFrame rx_buf;
    RandRgFrame tx_buf;
    rand_rg_node_state_t state;
} RandRgNodeProxy, *RandRgNodeProxyPtr;

typedef struct
{
    int64 stamp_slides[ RAND_RG_SLOT_NUM ];
    rand_rg_dev_id_t valid_cnt;
    int64 final_stamp_slide;
} RandRgSyncing, *RandRgSyncingPtr;

typedef struct 
{
    int64 tx_stamps[ RAND_RG_SLOT_NUM ];
    int64 rx_stamps[ RAND_RG_SLOT_NUM ];
    int16 pdoa_vals[ RAND_RG_SLOT_NUM ];
    double clk_drifts[ RAND_RG_SLOT_NUM ];
    double ranges[ RAND_RG_SLOT_NUM ];
    double azimuths[ RAND_RG_SLOT_NUM ];
    double elevations[ RAND_RG_SLOT_NUM ];
    uint8 frame_cnt[ RAND_RG_SLOT_NUM ];
} RandRgPositioning, *RandRgPositioningPtr;

#endif