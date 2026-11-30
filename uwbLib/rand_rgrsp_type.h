#ifndef _RAND_RGRSP_TYPE
#define _RAND_RGRSP_TYPE

#include "common.h"

#define RAND_RGRSP_SLOT_NUM             DEV_NUM

#define RAND_RGRSP_AFRAME_ID_1          1
#define RAND_RGRSP_AFRAME_ID_2          2
#define RAND_RGRSP_RFRAME_ID_1          3
#define RAND_RGRSP_DFRAME_ID_1          4

#ifdef USE_BLE
#define RAND_RGRSP_AFRAME_SLOT_DUR_US   1200
#define RAND_RGRSP_RFRAME_SLOT_DUR_US   1200
#define RAND_RGRSP_STRIP_DUR_US         40000
#else
#define RAND_RGRSP_AFRAME_SLOT_DUR_US   1000
#define RAND_RGRSP_RFRAME_SLOT_DUR_US   1000
#define RAND_RGRSP_DFRAME_SLOT_DUR_US   1000
#if ( DEV_NUM == 20 )
#define RAND_RGRSP_STRIP_DUR_US         20000
#elif ( DEV_NUM == 5 )
#define RAND_RGRSP_STRIP_DUR_US					35000
#endif
#endif

#define RAND_RGRSP_PDOA_WIN_LEN         3

#define RAND_RGRSP_AFRAME_NUM           ( RAND_RGRSP_SLOT_NUM << 1 )
#define RAND_RGRSP_RFRAME_NUM           ( RAND_RGRSP_SLOT_NUM )
#define RAND_RGRSP_DFRAME_NUM           ( RAND_RGRSP_SLOT_NUM )
#define RAND_RGRSP_TOTAL_FRAME_NUM      ( RAND_RGRSP_AFRAME_NUM + RAND_RGRSP_RFRAME_NUM )

#define RAND_RGRSP_SPFRM_DUR_US 		( RAND_RGRSP_AFRAME_SLOT_DUR_US * RAND_RGRSP_AFRAME_NUM + RAND_RGRSP_RFRAME_SLOT_DUR_US * RAND_RGRSP_RFRAME_NUM + RAND_RGRSP_STRIP_DUR_US )

#define FROM_DEVID_TO_INDEX( x )        ( x - 1 )
#define FROM_FRAMETYPE_TO_INDEX( x )    ( x - 1 )

// Length is chosen to make aframe have equal bytes as rframe - WM, 20230912.
#ifdef LOW_BIT_RATE
#define RAND_RGRSP_COMM_CONTENT_LENGTH  ( 34 )
#else
#define RAND_RGRSP_COMM_CONTENT_LENGTH  ( 72 )
#endif

typedef uint8 rand_rgrsp_dev_id_t;
typedef uint8 rand_rgrsp_frame_type_t;
typedef uint8 rand_rgrsp_slot_id_t;
typedef int64 rand_rgrsp_stamp_t;
typedef int64 rand_rgrsp_full_stamp_t;
typedef int16 rand_rgrsp_short_stamp_t;
typedef uint8 rand_rgrsp_frame_cnt_t;

#pragma pack(1)
typedef struct
{
    rand_rgrsp_dev_id_t target_dev_id;
    uint8 length;
    uint8 content[ RAND_RGRSP_COMM_CONTENT_LENGTH ];
} RandRgrspCommPackage, *RandRgrspCommPackagePtr;
#pragma pack()

#pragma pack(1)
typedef struct
{
    rand_rgrsp_dev_id_t dev_id;
    rand_rgrsp_frame_type_t frame_type;
    rand_rgrsp_short_stamp_t tx_stamp;
    union
    {
        rand_rgrsp_full_stamp_t raw_tx_stamp;
        RandRgrspCommPackage comm_package;
    } aframe_flex_content;
} RandRgrspAFrame, *RandRgrspAFramePtr; // AOA frame, for aoa meas and package communication - WM, 20231030.
#pragma pack()

#pragma pack(1)
typedef struct 
{
    rand_rgrsp_dev_id_t dev_id;
    rand_rgrsp_frame_type_t frame_type;
    rand_rgrsp_short_stamp_t rx_stamps[ 2 ][ RAND_RGRSP_SLOT_NUM - 1 ];
} RandRgrspRFrame, *RandRgrspRFramePtr; // Responding frame, for rmark resp - WM, 20231030.
#pragma pack()

#pragma pack(1)
typedef struct
{
    rand_rgrsp_dev_id_t dev_id;
    rand_rgrsp_frame_type_t frame_type;
    uint16 dists[ RAND_RGRSP_SLOT_NUM - 1 ];
} RandRgrspDFrame, *RandRgrspDFramePtr; // Distance frame, for TWR results exchange - WM, 20231030.
#pragma pack()

typedef struct
{
    uint8 in_tx:1;
    uint8 in_capture:1;
    uint8 need_tx:1;
    uint8 reserve:5;
}   rand_rgrsp_node_state_t;

typedef struct 
{
    rand_rgrsp_dev_id_t dev_id;
    rand_rgrsp_stamp_t curr_spfrm_stamp;
    rand_rgrsp_stamp_t stamp_slip;
    RandRgrspRFrame rx_buf;
    RandRgrspAFrame aframe_tx_buf;  // Tx buffer is not shared among different frame types as they could be filled in at the same time - WM, 20231030.
	RandRgrspRFrame rframe_tx_buf;
    RandRgrspDFrame dframe_tx_buf;  
    rand_rgrsp_node_state_t state;
} RandRgrspNode, *RandRgrspNodePtr;

typedef struct 
{
    rand_rgrsp_full_stamp_t stamp_slides[ RAND_RGRSP_SLOT_NUM ];
} StampSlidePerNode, *StampSlidePerNodePtr;

typedef struct
{
    rand_rgrsp_full_stamp_t tx_stamps[ RAND_RGRSP_SLOT_NUM ][ 2 ];
    rand_rgrsp_full_stamp_t rx_stamps[ RAND_RGRSP_SLOT_NUM ][ 2 ];
    double clk_drifts[ RAND_RGRSP_SLOT_NUM ];
    float ranges[ RAND_RGRSP_SLOT_NUM ];
} RandRgrspRangingEg, *RandRgrspRangingEgPtr;

typedef struct
{
    rand_rgrsp_full_stamp_t stamp_slides[ RAND_RGRSP_SLOT_NUM ];
} RandRgrspSyncEg, *RandRgrspSyncEgPtr;

typedef struct
{
    int16 pdoa1_window[ RAND_RGRSP_PDOA_WIN_LEN ][ RAND_RGRSP_SLOT_NUM ];
    int16 pdoa2_window[ RAND_RGRSP_PDOA_WIN_LEN ][ RAND_RGRSP_SLOT_NUM ];
} RandRgrspAoaMeasEg, *RandRgrspAoaMeasEgPtr;

#pragma pack(1)
typedef struct
{
    rand_rgrsp_dev_id_t dev_id;
    int16 val;
} DualJumpMeas, *DualJumpMeasPtr;
#pragma pack()

#pragma pack()

#pragma pack(1)
typedef struct
{
    uint8   dev_id;
    uint8   los_flag;
    
    union 
    {
        int64 stamps[2];
        DualJumpMeas dual_jump_meas[5];
    } flex;
    
    uint16  dist;
    int16   aoa;
    int16   pdoa1;
    int16   pdoa2;
} PairMeas, *PairMeasPtr;

typedef struct
{
    uint8   frame_head[4];
    uint16  frame_num;
    
    PairMeas    pair_meass[ 19 ]; 
    
    uint8   dev_id;
    uint8   check;
    
    uint8   frame_end[4];
} ReportPack, *ReportPackPtr;
#pragma pack()

#endif