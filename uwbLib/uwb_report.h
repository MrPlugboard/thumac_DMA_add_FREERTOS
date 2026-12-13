#ifndef _UWB_REPORT
#define _UWB_REPORT

#include "common.h"

#define REPORT_TO_YAO           1
#define REPORT_TO_FLIGHT        2
#define REPORT_TO_HUA           3
#define REPORT_TO_HUA2					5
#define MSG_TYPE_LOCAL_DISTS_AND_SELF_AOAS   6

#define UWB_REPORT_CONSUMER_NAME_TO_PROTOCOL_ID( name ) REPORT_TO_##name

#define HUA_MAX_NEIGHBOR_NUM    8
#define YAW_MAX_NEIGHBOR_NUM    19
#define FLIGHT_MAX_NEIGHBOR_NUM 4

#pragma pack(1)
typedef struct 
{
    uint8 head1;
    uint8 head2;
    uint16 length;
    uint8 sn[12];
    uint8 interval;
    uint8 battery;

    uint16 pair_dev_id[ HUA_MAX_NEIGHBOR_NUM ];
    int64 bearings[ HUA_MAX_NEIGHBOR_NUM ];
    int64 ranges[ HUA_MAX_NEIGHBOR_NUM ];
    int64 pair_positions[ 3 ][ HUA_MAX_NEIGHBOR_NUM ];
    int64 self_position[ 3 ];

    uint8 type;
    uint8 status;
    uint8 msg_id;
    uint8 crc;
} MsgReporToHua, *MsgReporToHuaPtr;
#pragma pack()

#pragma pack(1)
typedef struct 
{
    uint8 head1;
    uint8 head2;
    uint16 length;
    uint32 dev_id;

    struct
    {
				uint16 	swarm_id;
        uint8   dev_id;
        uint8   los_flag;
        union 
        {
            int64 stamps[2];
            struct
            {
                uint8 dev_id;
                int16 val;
            }  dual_jump_meas[5];
        } flex;
    
        uint16  dist;
        int16   aoa;
        int16   pdoa1;
        int16   pdoa2;
    }    pair_meass[ YAW_MAX_NEIGHBOR_NUM ]; 
	
    uint8 type;
    uint8 status;
    uint8 msg_id;
    uint8 crc;
} MsgReporToHua2, *MsgReporToHua2Ptr;
#pragma pack()

#pragma pack(1)
typedef struct
{
    uint8   frame_head[4];
    uint16  frame_num;
    
    struct
    {
        uint8   dev_id;
        uint8   los_flag;
        union 
        {
            int64 stamps[2];
            struct
            {
                uint8 dev_id;
                int16 val;
            }  dual_jump_meas[5];
        } flex;
    
        uint16  dist;
        int16   aoa;
        int16   pdoa1;
        int16   pdoa2;
    }    pair_meass[ YAW_MAX_NEIGHBOR_NUM ]; 
    
    uint8   dev_id;
    uint8   check;
    
    uint8   frame_end[4];    
} MsgReporToYao, *MsgReporToYaoPtr;
#pragma pack()

#pragma pack(1)
typedef struct
{
    uint8 head[2];
    struct
    {
        uint16 range;
        int16 azimuth;
        int16 elevation;
    } pair_meass[ FLIGHT_MAX_NEIGHBOR_NUM ];
    uint8 crc;
} MsgReporToFlight, *MsgReporToFlightPtr;
#pragma pack()

#pragma pack(1)
typedef struct
{
    uint8 head1;
    uint8 head2;
    uint16 length;
    
    uint32 dev_id;

    float pos[ 3 ];
    float cov[ 6 ];

    uint8 type;
    uint8 status;
    uint8 msg_cnt;
    uint8 crc;
} Msg2DPoseReport, *Msg2DPoseReportPtr;
#pragma pack()

#pragma pack(1)
typedef struct
{
    uint8 head1;
    uint8 head2;
    uint16 length;

    uint32 dev_id;
    int16 dists[ ( 20 * 19 >> 1 ) ];
    int16 aoas[ 19 ];

    uint8 type;
    uint8 status;
    uint8 msg_id;
    uint8 crc;
} local_dists_and_self_aoas_msg_t, *local_dists_and_self_aoas_msg_ptr;
#pragma pack()

void uwb_report_fillin_self_devid( uint8 msg_type, uint8 dev_id );
void uwb_report_fillin_range( uint8 msg_type, uint16 range, uint8 self_dev_id, uint8 pair_dev_id );
void uwb_report_fillin_pdoa( uint8 msg_type, int16 pdoa, uint8 pdoa_idx, uint8 self_dev_id, uint8 pair_dev_id );
void uwb_report_fillin_framenum( uint8 msg_type, uint8 frame_num );
void uwb_report_fillin_aoa( uint8 msg_type, uint8 self_dev_id, uint8 pair_dev_id, int16 azimuth, int16 elevation );
void uwb_report_mark_ready();
uint8 uwb_report_check_ready();
void uwb_report_fillin_remains_and_send( uint8 msg_type, void (*cb) ( uint32 len, uint8* ptr ) );
void uwb_report_fillin_tdma_peer(uint8 self_dev_id, uint8 pair_dev_id, uint8 angle_valid);
void uwb_report_fillin_stamps( uint8 msg_type, int64 tx_stamp, int64 rx_stamp, uint8 self_dev_id, uint8 pair_dev_id );
void uwb_report_fillin_tdoa( uint8 msg_type, int16 tdoa_val, uint8 tdoa_id, uint8 self_dev_id, uint8 pair_dev_id, uint8 target_dev_id );
void uwb_report_fillin_pair_aoa( uint8 msg_type, int16 aoa_val, uint8 aoa_id, uint8 self_dev_id, uint8 pair_dev_id, uint8 target_dev_id );
void uwb_report_fillin_pair_range( uint8 msg_type, uint8 pair_dev_id_1, uint8 pair_dev_id_2, int16 dist );
void* genenrate_and_get_pose_report_msg( void );

#endif