#include "uwb_report.h"
#include "cmd_task.h"
#include "FreeRTOS.h"
#include "task.h"

#define UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ( ( pair_dev_id < self_dev_id ) ? ( pair_dev_id - 1 ) : ( pair_dev_id - 2 ) )
#define UWB_REPORT_COMMON_BUF_TO_MSG( buffer, MsgType ) ( *( MsgType##Ptr )buffer )

static volatile uint8 msg_ready_flag = 0;
static volatile uint8 msg_buffer[ 600 ] = { 0 };
static volatile uint8 tx_buffer[ 600 ] = { 0 };

static uint16 last_pdoa1[ 20 ] = {0};
static uint16 last_pdoa2[ 20 ] = {0};

void uwb_report_fillin_self_devid( uint8 msg_type, uint8 dev_id )
{
    if( msg_type == REPORT_TO_HUA )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua ).sn[0] = dev_id;
    }
    else if( msg_type == REPORT_TO_YAO )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToYao ).dev_id = dev_id;
    }
    else if( msg_type == REPORT_TO_HUA2 )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua2 ).dev_id = dev_id;
    }
    else if( msg_type == MSG_TYPE_LOCAL_DISTS_AND_SELF_AOAS )
    {
        ( ( local_dists_and_self_aoas_msg_ptr )msg_buffer )->dev_id = dev_id;
    }
    return;
}

void uwb_report_fillin_range( uint8 msg_type, uint16 range, uint8 self_dev_id, uint8 pair_dev_id )
{
    if( msg_type == REPORT_TO_HUA && pair_dev_id <= ( HUA_MAX_NEIGHBOR_NUM + 1 ) )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua ).ranges[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ] = range;
    }
    else if( msg_type == REPORT_TO_YAO && pair_dev_id <= ( YAW_MAX_NEIGHBOR_NUM + 1 ) )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToYao ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].dist = range;
        if (range != 0)
            UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToYao ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].dev_id = pair_dev_id;
    }
    else if( msg_type == REPORT_TO_FLIGHT && pair_dev_id <= ( FLIGHT_MAX_NEIGHBOR_NUM + 1 ) )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToFlight ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].range = range;
    }
    else if( msg_type == REPORT_TO_HUA2 && pair_dev_id <= ( YAW_MAX_NEIGHBOR_NUM + 1 ) )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua2 ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].dist = range;
        if (range != 0)
            UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua2 ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].dev_id = pair_dev_id;
    }
    else if( msg_type == MSG_TYPE_LOCAL_DISTS_AND_SELF_AOAS )
    {
        uwb_report_fillin_pair_range( msg_type, self_dev_id, pair_dev_id, range );  // Self dist meas and pair dist meas are all saved into one buffer - WM, 20231031.
    }
}

void uwb_report_fillin_pdoa( uint8 msg_type, int16 pdoa, uint8 pdoa_idx, uint8 self_dev_id, uint8 pair_dev_id )
{
    if( msg_type == REPORT_TO_HUA && pair_dev_id <= ( HUA_MAX_NEIGHBOR_NUM + 1 ) )
    {
        (( int16* )&UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua ).bearings[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ] )[ pdoa_idx - 1 ] = pdoa;
    }
    else if( msg_type == REPORT_TO_YAO && pair_dev_id <= ( YAW_MAX_NEIGHBOR_NUM + 1 ) )
    {
        if( pdoa_idx == 1 )
            UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToYao ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].pdoa1 = pdoa;
        else if( pdoa_idx == 2 )
            UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToYao ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].pdoa2 = pdoa;
    }
    else if( msg_type == REPORT_TO_FLIGHT && pair_dev_id <= ( FLIGHT_MAX_NEIGHBOR_NUM + 1 ) )
    {
        if( pdoa_idx == 1 )
            UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToFlight ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].azimuth = pdoa;
        else if( pdoa_idx == 2 )
            UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToFlight ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].elevation = pdoa;
    }
		else if( msg_type == REPORT_TO_HUA2 && pair_dev_id <= ( YAW_MAX_NEIGHBOR_NUM + 1 ) )
		{
				if( pdoa_idx == 1 )
            UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua2 ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].pdoa1 = pdoa;
        else if( pdoa_idx == 2 )
            UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua2 ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].pdoa2 = pdoa;
		}
}

void uwb_report_fillin_framenum( uint8 msg_type, uint8 frame_num )
{
    if( msg_type == REPORT_TO_HUA )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua ).msg_id = frame_num;
    }
    else if( msg_type == REPORT_TO_YAO )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToYao ).frame_num = frame_num;
    }
    else if( msg_type == REPORT_TO_HUA2 )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua2 ).msg_id = frame_num;
    }
    else if( msg_type == MSG_TYPE_LOCAL_DISTS_AND_SELF_AOAS )
    {
        ( ( local_dists_and_self_aoas_msg_ptr )msg_buffer )->msg_id = frame_num;
    }
}

void uwb_report_fillin_tdma_peer(uint8 self_dev_id, uint8 pair_dev_id, uint8 angle_valid)
{
    uint8 index = UWB_REPORT_DEV_ID_TO_INDEX(self_dev_id, pair_dev_id);
    MsgReporToHua2Ptr report = (MsgReporToHua2Ptr)msg_buffer;
    report->pair_meass[index].dev_id = pair_dev_id;
    report->pair_meass[index].los_flag = 0x80U | (angle_valid ? 1U : 0U);
}

void uwb_report_fillin_stamps( uint8 msg_type, int64 tx_stamp, int64 rx_stamp, uint8 self_dev_id, uint8 pair_dev_id ) 
{
    if( msg_type == REPORT_TO_YAO )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToYao ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].flex.stamps[ 0 ] = tx_stamp;
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToYao ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].flex.stamps[ 1 ] = rx_stamp;
    }
		else if( msg_type == REPORT_TO_HUA2 )
		{
				UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua2 ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].flex.stamps[ 0 ] = tx_stamp;
				UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua2 ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].flex.stamps[ 1 ] = rx_stamp;
		}
}

void uwb_report_fillin_tdoa( uint8 msg_type, int16 tdoa_val, uint8 tdoa_id, uint8 self_dev_id, uint8 pair_dev_id, uint8 target_dev_id )
{
    if( msg_type == REPORT_TO_YAO )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToYao ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].flex.dual_jump_meas[ tdoa_id - 1 ].dev_id = target_dev_id;
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToYao ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].flex.dual_jump_meas[ tdoa_id - 1 ].val = tdoa_val;
    }
		else if( msg_type == REPORT_TO_HUA2 )
		{
				UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua2 ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].flex.dual_jump_meas[ tdoa_id - 1 ].dev_id = target_dev_id;
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua2 ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].flex.dual_jump_meas[ tdoa_id - 1 ].val = tdoa_val;
		}
}

void uwb_report_fillin_pair_aoa( uint8 msg_type, int16 aoa_val, uint8 aoa_id, uint8 self_dev_id, uint8 pair_dev_id, uint8 target_dev_id )
{
    if( msg_type == REPORT_TO_YAO )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToYao ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].flex.dual_jump_meas[ aoa_id + 1 ].dev_id = target_dev_id;
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToYao ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].flex.dual_jump_meas[ aoa_id + 1 ].val = aoa_val;
    }
    else if( msg_type == REPORT_TO_HUA2 )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua2 ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].flex.dual_jump_meas[ aoa_id + 1 ].dev_id = target_dev_id;
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua2 ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].flex.dual_jump_meas[ aoa_id + 1 ].val = aoa_val;
    }
}

void uwb_report_fillin_aoa( uint8 msg_type, uint8 self_dev_id, uint8 pair_dev_id, int16 azimuth, int16 elevation )
{
    if( msg_type == REPORT_TO_YAO )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToYao ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].aoa = azimuth;
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToYao ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].dev_id = pair_dev_id;
    }
    else if( msg_type == REPORT_TO_HUA2 )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua2 ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].aoa = azimuth;
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToHua2 ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].dev_id = pair_dev_id;
    }
    else if( msg_type == REPORT_TO_FLIGHT )
    {
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToFlight ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].azimuth = azimuth;
        UWB_REPORT_COMMON_BUF_TO_MSG( msg_buffer, MsgReporToFlight ).pair_meass[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ].elevation = elevation;
    }
    else if( msg_type == MSG_TYPE_LOCAL_DISTS_AND_SELF_AOAS )
    {
        ( ( local_dists_and_self_aoas_msg_ptr )msg_buffer )->aoas[ UWB_REPORT_DEV_ID_TO_INDEX( self_dev_id, pair_dev_id ) ] = ( ( azimuth == 0 ) ? 360 : azimuth ); // Use 360 instead of 0, non-zero indicating valid aoa meas - WM, 20231031.
    }
}

void uwb_report_fillin_pair_range( uint8 msg_type, uint8 pair_dev_id_1, uint8 pair_dev_id_2, int16 dist )
{
    if( msg_type == MSG_TYPE_LOCAL_DISTS_AND_SELF_AOAS )
    {
        uint8 pair_dev_id_small, pair_dev_id_large;
        if( pair_dev_id_1 > pair_dev_id_2 )
        {
            pair_dev_id_small = pair_dev_id_2;
            pair_dev_id_large = pair_dev_id_1;
        }
        else if( pair_dev_id_1 < pair_dev_id_2 )
        {
            pair_dev_id_small = pair_dev_id_1;
            pair_dev_id_large = pair_dev_id_2;
        }
        else return;

        pair_dev_id_large -= 2; // Minus 1 and another 1 - WM, 20231031.
        uint16 index = 0;
        while( pair_dev_id_large )
        {
            index += pair_dev_id_large;
            pair_dev_id_large--;
        }
        index += ( pair_dev_id_small - 1 );

        if( ( ( local_dists_and_self_aoas_msg_ptr )msg_buffer )->dists[ index ] != 0 && 
            ( ( local_dists_and_self_aoas_msg_ptr )msg_buffer )->dists[ index ] != dist )   // If this index has already been filled, then this should be from another side of pair - WM, 20231031.
        {
            ( ( local_dists_and_self_aoas_msg_ptr )msg_buffer )->dists[ index ] = ( ( ( local_dists_and_self_aoas_msg_ptr )msg_buffer )->dists[ index ] + dist ) >> 1;
        }
        else
        {
            ( ( local_dists_and_self_aoas_msg_ptr )msg_buffer )->dists[ index ] = dist;
        }
    }
}

void uwb_report_mark_ready()
{
    msg_ready_flag = 1;
}

uint8 uwb_report_check_ready()
{
    return msg_ready_flag;
}

void uwb_report_fillin_remains_and_send( uint8 msg_type, void (*cb) ( uint32 len, uint8* ptr ) )
{
    if( msg_type == REPORT_TO_HUA )
    {
        taskENTER_CRITICAL();
        memcpy( ( void* )tx_buffer, ( void* )msg_buffer, sizeof( MsgReporToHua ) );
        memset( ( void* )msg_buffer, 0, sizeof( MsgReporToHua ) );
        msg_ready_flag = 0;
        taskEXIT_CRITICAL();

        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua ).head1 = 0xeb;
        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua ).head2 = 0x90;
        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua ).length = 378;
        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua ).interval = 20;

        uint8 i;
        for( i = 0; i < HUA_MAX_NEIGHBOR_NUM; i++ ) 
        {
            int16 raw_pdoa1 = ( ( int16* )&UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua ).bearings[ i ] )[ 0 ];
            int16 raw_pdoa2 = ( ( int16* )&UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua ).bearings[ i ] )[ 1 ];
            if( raw_pdoa1 != 0 && raw_pdoa2 != 0 )
            {
                double azimuth;
                raw_pdoa_to_azi_elev( raw_pdoa1, raw_pdoa2, &azimuth, NULL, uwb_config.pdoa1, uwb_config.pdoa2 );
                UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua ).bearings[ i ] = ( int16 )azimuth;

                if( UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua ).ranges[ i ] != 0 )
                {
                    UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua ).pair_dev_id[ i ] = 
                    ( ( i + 1 ) < UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua ).sn[ 0 ] ) ? ( i + 1 ) : ( i + 2 );
                }
            }
            else if( raw_pdoa1 != 0 || raw_pdoa2 != 0 )
            {
                UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua ).bearings[ i ] = 0;
            }
        }

        if( cb )
        cb( sizeof( MsgReporToHua ), ( uint8* )tx_buffer );
    }
		else if( msg_type == REPORT_TO_HUA2 )
		{
				taskENTER_CRITICAL();
        memcpy( ( void* )tx_buffer, ( void* )msg_buffer, sizeof( MsgReporToHua2 ) );
        memset( ( void* )msg_buffer, 0, sizeof( MsgReporToHua2 ) );
        msg_ready_flag = 0;
        taskEXIT_CRITICAL();
			
				UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).head1 = 0xeb;
				UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).head2 = 0x90;
				UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).length = 540;
				UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).type = 0x32;
				UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).status = 1;
				
				uint8 i;
				for( i = 0; i < YAW_MAX_NEIGHBOR_NUM; i++ )
				{
					if (UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).pair_meass[i].dev_id != 0)
						continue;
						if( UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).pair_meass[ i ].pdoa1 != 0 &&
								UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).pair_meass[ i ].pdoa2 != 0 )
						{
								if( UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).pair_meass[ i ].dist != 0 )
								{
										UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).pair_meass[ i ].dev_id = 
										( ( i + 1 ) < UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).dev_id ) ? ( i + 1 ) : ( i + 2 );
									
										continue;
								}
						}
						
						memset( ( void* )&UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).pair_meass[ i ], 0, sizeof( UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).pair_meass[ i ] ) );
				}

				UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).crc = 
				cascaded_add( ( uint8* )&UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).length, 
				( uint16 )( ( uint8* )&UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).crc - ( uint8* )&UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToHua2 ).length ) );

				if( cb )
				cb( sizeof( MsgReporToHua2 ), ( uint8* )tx_buffer );
		}
    else if( msg_type == MSG_TYPE_LOCAL_DISTS_AND_SELF_AOAS )
    {
				static uint8 frame_id = 0;
        taskENTER_CRITICAL();
        memcpy( ( void* )tx_buffer, ( void* )msg_buffer, sizeof( local_dists_and_self_aoas_msg_t ) );
        memset( ( void* )msg_buffer, 0, sizeof( local_dists_and_self_aoas_msg_t ) );
        msg_ready_flag = 0;
        taskEXIT_CRITICAL();

        ( ( local_dists_and_self_aoas_msg_ptr )tx_buffer )->head1 = 0xeb;
        ( ( local_dists_and_self_aoas_msg_ptr )tx_buffer )->head2 = 0x90;
        ( ( local_dists_and_self_aoas_msg_ptr )tx_buffer )->length = 426;
        ( ( local_dists_and_self_aoas_msg_ptr )tx_buffer )->type = 0x36;
        ( ( local_dists_and_self_aoas_msg_ptr )tx_buffer )->status = 1;
				( ( local_dists_and_self_aoas_msg_ptr )tx_buffer )->msg_id = frame_id++;

        ( ( local_dists_and_self_aoas_msg_ptr )tx_buffer )->crc = cascaded_add( 
            ( uint8* )&( ( ( local_dists_and_self_aoas_msg_ptr )tx_buffer )->length ),
            ( uint16 )( ( uint8* )&( ( ( local_dists_and_self_aoas_msg_ptr )tx_buffer )->crc ) - ( uint8* )&( ( ( local_dists_and_self_aoas_msg_ptr )tx_buffer )->length ) )
         );

        if( cb )
        cb( sizeof( local_dists_and_self_aoas_msg_t ), ( uint8* )tx_buffer );
    }
    else if( msg_type == REPORT_TO_YAO )
    {
        taskENTER_CRITICAL();
        memcpy( ( void* )tx_buffer, ( void* )msg_buffer, sizeof( MsgReporToYao ) );
        memset( ( void* )msg_buffer, 0, sizeof( MsgReporToYao ) );
        msg_ready_flag = 0;
        taskEXIT_CRITICAL();

        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).frame_head[ 0 ] = 0xaa;
        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).frame_head[ 1 ] = 0x55;
        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).frame_head[ 2 ] = 0xa5;
        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).frame_head[ 3 ] = 0x5a;
        
        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).frame_end[ 0 ] = 0x0d;
        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).frame_end[ 1 ] = 0x0a;
        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).frame_end[ 2 ] = 0x0d;
        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).frame_end[ 3 ] = 0x0a;

        uint8 i;
        for( i = 0; i < YAW_MAX_NEIGHBOR_NUM; i++ )
        {
            if (UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).pair_meass[i].dev_id != 0)
                continue;
            if( UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).pair_meass[ i ].pdoa1 != 0 &&
                UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).pair_meass[ i ].pdoa2 != 0 )
            {
//                adjust_pdoas( &UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).pair_meass[ i ].pdoa1, 
//                              &UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).pair_meass[ i ].pdoa2,
//															uwb_config.pdoa1, uwb_config.pdoa2 );
//								double azimuth;
//                pdoa_to_azi_elev( UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).pair_meass[ i ].pdoa1, 
//                                  UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).pair_meass[ i ].pdoa2,
//                                  &azimuth, NULL );
//								UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).pair_meass[ i ].aoa = ( int16 )azimuth;
                if( UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).pair_meass[ i ].dist != 0 )
                {
                    UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).pair_meass[ i ].dev_id = 
                    ( ( i + 1 ) < UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).dev_id ) ? ( i + 1 ) : ( i + 2 );
									
										continue;
                }	
            }
            memset( ( void* )&UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).pair_meass[ i ], 0, 
                sizeof( UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).pair_meass[ i ] ) );
        }

        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).check = 
        cascaded_xor( ( uint8* )tx_buffer, ( uint16 )( ( uint8* )&UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToYao ).check - ( uint8* )tx_buffer ) + 1 );

        if( cb )
        cb( sizeof( MsgReporToYao ), ( uint8* )tx_buffer );
    }
    else if( msg_type == REPORT_TO_FLIGHT )
    {
        taskENTER_CRITICAL();
        memcpy( ( void* )tx_buffer, ( void* )msg_buffer, sizeof( MsgReporToFlight ) );
        memset( ( void* )msg_buffer, 0, sizeof( MsgReporToFlight ) );
        msg_ready_flag = 0;
        taskEXIT_CRITICAL();

        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToFlight ).head[ 0 ] = 0xeb;
        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToFlight ).head[ 1 ] = 0x90;
        
        uint8 i;
        for( i = 0; i < FLIGHT_MAX_NEIGHBOR_NUM; i++ )
        {
            if( UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToFlight ).pair_meass[ i ].azimuth != 0 &&
                UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToFlight ).pair_meass[ i ].elevation != 0 )
            {
//								double azimuth, elevation;
//								raw_pdoa_to_azi_elev( UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToFlight ).pair_meass[ i ].azimuth, 
//                                UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToFlight ).pair_meass[ i ].elevation, &azimuth, &elevation,
//																uwb_config.pdoa1, uwb_config.pdoa2 );
//								UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToFlight ).pair_meass[ i ].azimuth = ( int16 )azimuth;
//								UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToFlight ).pair_meass[ i ].elevation = ( int16 )elevation;
							;
            }
            else
            {
                UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToFlight ).pair_meass[ i ].azimuth = 0;
                UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToFlight ).pair_meass[ i ].elevation = 0;
            }
        }

        UWB_REPORT_COMMON_BUF_TO_MSG( tx_buffer, MsgReporToFlight ).crc = 
        cascaded_xor( ( uint8* )tx_buffer, sizeof( MsgReporToFlight ) - 1 );

        if( cb )
        cb( sizeof( MsgReporToFlight ), ( uint8* )tx_buffer );
    }
}

void* genenrate_and_get_pose_report_msg( void )
{
    Msg2DPoseReportPtr msg_ptr = ( Msg2DPoseReportPtr )tx_buffer;

    msg_ptr->head1 = 0xeb;
    msg_ptr->head2 = 0x90;
    msg_ptr->length = 0x2c;
    msg_ptr->dev_id = uwb_config.id;    // Directly from FLASH.
    msg_ptr->pos[ 0 ] = uwb_config.pos[ 0 ];
    msg_ptr->pos[ 1 ] = uwb_config.pos[ 1 ];
    msg_ptr->pos[ 2 ] = uwb_config.att[ 0 ];
    memset( ( void* )&msg_ptr->cov, 0, 6 * sizeof( float ) );
    msg_ptr->type = 0x34;
    msg_ptr->status = 0;
    msg_ptr->msg_cnt = 0;
    msg_ptr->crc = cascaded_add( ( uint8* )&msg_ptr->length, ( uint8* )&msg_ptr->crc - ( uint8* )&msg_ptr->length );

    // cb( ( uint8* )tx_buffer, sizeof( Msg2DPoseReport) );

    return ( void* )tx_buffer;
}
