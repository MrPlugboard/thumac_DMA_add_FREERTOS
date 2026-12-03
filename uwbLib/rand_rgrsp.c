#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>

#include "nrf_drv_timer.h"
#include "nrf.h"
#include "nrf_drv_uart.h"
#include "nrf_delay.h"

#include "deca_device_api.h"
#include "deca_vals.h"

#include "exti.h"
#include "uart.h"
#include "rtc.h"
#include "wdt.h"

#include "rand_rgrsp_type.h"
#include "rand_rgrsp_ranging.h"
#include "rand_rgrsp_sync.h"
#include "rand_rgrsp_frame.h"
#include "rand_rgrsp_frame_cnt.h"
#include "rand_rgrsp_aoa_meas.h"
#include "rand_rgrsp_comm.h"
#include "thumac_rtos.h"
#include "thumac_diag.h"
#include "thumac_profile.h"
#include "FreeRTOS.h"
#include "task.h"

#include "cmd_task.h"
#include "uwb_report.h"

#include "thuwb_platform.h"
#include "thuwb_chip.h"
#define RAND_RGRSP_AFRAME_NUM           ( RAND_RGRSP_SLOT_NUM << 1 )
#define RAND_RGRSP_RFRAME_NUM           ( RAND_RGRSP_SLOT_NUM )
#define RAND_RGRSP_TOTAL_FRAME_NUM      ( RAND_RGRSP_AFRAME_NUM + RAND_RGRSP_RFRAME_NUM )

#define RAND_RGRSP_SPFRM_DUR_US 		( RAND_RGRSP_AFRAME_SLOT_DUR_US * RAND_RGRSP_AFRAME_NUM + RAND_RGRSP_RFRAME_SLOT_DUR_US * RAND_RGRSP_RFRAME_NUM + RAND_RGRSP_STRIP_DUR_US )

#ifndef LOW_BIT_RATE
#ifdef USE_BLE
#define RAND_RGRSP_TX_PRE_DUR_US_A1     890
#define RAND_RGRSP_TX_PRE_DUR_US_A2     800
#define RAND_RGRSP_TX_PRE_DUR_US_R1     800
#else
#define RAND_RGRSP_TX_PRE_DUR_US_A1     720
#define RAND_RGRSP_TX_PRE_DUR_US_A2     720
#define RAND_RGRSP_TX_PRE_DUR_US_R1     720
#define RAND_RGRSP_TX_PRE_DUR_US_D1			720
// #define RAND_RGRSP_TX_PRE_DUR_US_A2     600
// #define RAND_RGRSP_TX_PRE_DUR_US_R1     600
#endif
#endif

#ifdef LOW_BIT_RATE
#ifdef USE_BLE
#define RAND_RGRSP_TX_PRE_DUR_US_A1     1230
#define RAND_RGRSP_TX_PRE_DUR_US_A2     970
#define RAND_RGRSP_TX_PRE_DUR_US_R1     970
#else
#define RAND_RGRSP_TX_PRE_DUR_US_A1     1090
#define RAND_RGRSP_TX_PRE_DUR_US_A2     1090
#define RAND_RGRSP_TX_PRE_DUR_US_R1     1090
#define RAND_RGRSP_TX_PRE_DUR_US_D1			1090
// #define RAND_RGRSP_TX_PRE_DUR_US_A2     770
// #define RAND_RGRSP_TX_PRE_DUR_US_R1     770
#endif
#endif

// 1 means there is raw tx stamp in aframe, and reports this raw stamp through uart.
// 2 means there is comm pkg in aframe, and reports additional tdoa & aoa through uart.
// - WM, 20230912.
#define FLEX_REPORT_MODE      	1	

// 0 means rframe contains rmark only, while 1 means half of rframe contains aoa - WM, 20230912.
#define BROADCAST_AOA_VAL				0

#define IO1_CPU_PPS_OUT		NRF_GPIO_PIN_MAP(0,15)
#define IO2_CPU_PPS_OUT		NRF_GPIO_PIN_MAP(0,17)

volatile RandRgrspNode node;
static nrf_drv_timer_t* nrf_timer_ptr = NULL;
static volatile uint8 flag = 0;

#if ( RAND_RGRSP_SLOT_NUM == 2 )
rand_rgrsp_slot_id_t aframe_slot_id_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ] = { { 1, 3 }, { 2, 4 } };
rand_rgrsp_slot_id_t rframe_slot_id_allocs[ RAND_RGRSP_SLOT_NUM ] = { 1, 2 };
#elif ( RAND_RGRSP_SLOT_NUM == 3 )
rand_rgrsp_slot_id_t aframe_slot_id_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ] = { { 1, 4 }, { 2, 5 }, { 3, 6 } };
rand_rgrsp_slot_id_t rframe_slot_id_allocs[ RAND_RGRSP_SLOT_NUM ] = { 1, 2, 3 };
#elif ( RAND_RGRSP_SLOT_NUM == 5 )
rand_rgrsp_slot_id_t aframe_slot_id_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ] = { { 1, 6 }, { 2, 7 }, { 3, 8 }, { 4, 9 }, { 5, 10 } };
rand_rgrsp_slot_id_t rframe_slot_id_allocs[ RAND_RGRSP_SLOT_NUM ] = { 1, 2, 3, 4, 5 };
#elif ( RAND_RGRSP_SLOT_NUM == 20 )
rand_rgrsp_slot_id_t aframe_slot_id_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ] = 
{ 
	{ 1, 21 }, 
	{ 2, 22 }, 
	{ 3, 23 },
	{ 4, 24 },
	{ 5, 25 },
	{ 6, 26 },
	{ 7, 27 },
	{ 8, 28 },
	{ 9, 29 },
	{ 10, 30 },
	{ 11, 31 }, 
	{ 12, 32 }, 
	{ 13, 33 },
	{ 14, 34 },
	{ 15, 35 },
	{ 16, 36 },
	{ 17, 37 },
	{ 18, 38 },
	{ 19, 39 },
	{ 20, 40 },
};
rand_rgrsp_slot_id_t rframe_slot_id_allocs[ RAND_RGRSP_SLOT_NUM ] = 
{ 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20 };
rand_rgrsp_slot_id_t dframe_slot_id_allocs[ RAND_RGRSP_SLOT_NUM ] = 
{ 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20 };
#endif

static uint8 report_pack_frame_head[ 4 ] = { 0xAA, 0x55, 0xA5, 0x5A };
static uint8 report_pack_frame_end[ 4 ] = { 0x0D, 0x0A, 0x0D, 0x0A };

static volatile uint8 rf_channel = 1;

// Just get the azimuth, Z axis points to ground as on the UWB module - WM @ 20230907.
static int16 pdoa_to_aoa( int16 pdoa1, int16 pdoa2 )
{
	if( pdoa1 == 0 || pdoa2 == 0 ) return 0;

	
	int16 aoa = -180 + (atan2(sqrt(3) * (double)pdoa1, 2 * (double)pdoa2 - (double)pdoa1))/3.1415926535*180;

	

	if( uwb_config.aoaCoef[0] != 0 )
	{
		if( aoa < uwb_config.aoaCoef[0] ) aoa = uwb_config.aoaCoef[0];
		if( aoa > uwb_config.aoaCoef[36] ) aoa = uwb_config.aoaCoef[36];
	}

	uint8 i;
	for( i = 0; i < 36; i++ )	
	{
		if( aoa >= uwb_config.aoaCoef[i] && aoa <= uwb_config.aoaCoef[i + 1] )
		{
			aoa = -180. + 10. * i + uwb_config.aoaCoefK[i] * (float)( aoa - uwb_config.aoaCoef[i] );
			break;
		}
	}
	if( aoa < -180 ) aoa += 360;
	if( aoa > 180 ) aoa -= 360;
	return aoa;
}

static void switch_rf_channel_to( uint8 ch )
{
    if( ch == 2 ) {
        VC1_L;     /* VC1 output low level */ 
        VC2_H;     /* VC2 output high level */ 
				rf_channel = 2;
    } else {
        VC1_H;     /* VC1 output high level */ 
        VC2_L;     /* VC2 output low level */ 
				rf_channel = 1;
    }
}

static UBaseType_t mutexon(void)
{
    /* Works in both the GPIOTE callback and the timer callback. */
    return taskENTER_CRITICAL_FROM_ISR();
}

static void mutexoff(UBaseType_t saved_mask)
{
    taskEXIT_CRITICAL_FROM_ISR(saved_mask);
}

extern thuwb_chip_t thuwb_chip;
static thuwb_chip_tx_channel_t* p_tx_channel = NULL;
static thuwb_chip_rx_channel_t* p_rx_channel = NULL;

static thuwb_chip_ret_code_t start_tx_with_diag(thuwb_chip_start_tx_mode_t mode,
                                                 uint8_t from_timer)
{
    thuwb_chip_ret_code_t result = p_tx_channel->start_tx(p_tx_channel, mode);
    if (from_timer) {
        thumac_diag.timer_tx_attempts++;
        if (result != THUWB_CHIP_SUCCESS) thumac_diag.timer_tx_failures++;
    } else {
        thumac_diag.mac_tx_attempts++;
        if (result != THUWB_CHIP_SUCCESS) thumac_diag.mac_tx_failures++;
    }
    return result;
}

static void rand_rgrsp_rx_ok_cb( const void* cb_data )
{
	UBaseType_t saved_mask = mutexon();
	p_rx_channel->turn_off_rx( p_rx_channel );
	mutexoff(saved_mask);

	if( node.state.need_tx )
	{
			p_tx_channel->turn_on_tx( p_tx_channel );
			if( start_tx_with_diag( THUWB_CHIP_START_TX_DELAYED, 0 ) != THUWB_CHIP_SUCCESS )
			{
				p_tx_channel->turn_off_tx( p_tx_channel );
				int64 rx_stamp = 0;
				int64 sys_time = 0;
				thuwb_chip.get_systime( &sys_time );
				p_rx_channel->turn_on_rx( p_rx_channel );
				p_rx_channel->set_preamble_timeout( p_rx_channel, ( 3 * RAND_RGRSP_SPFRM_DUR_US ) >> 3 );
				while( p_rx_channel->start_rx( p_rx_channel, THUWB_CHIP_START_RX_IMMEDIATE ) != THUWB_CHIP_SUCCESS );   // If TX failed, just start another RX.
				node.state.in_capture = 1;
				node.state.in_tx = 0;
				node.state.need_tx = 0;
				return;
			}
			else
			{
					node.state.in_capture = 0;
					node.state.in_tx = 1;
					node.state.need_tx = 0;
			}
	}
	
	if( node.state.in_capture == 0 )
	{
		saved_mask = mutexon();	// Sync with timer - WM, 20231030.
		if( !node.state.in_tx )
		{
			p_rx_channel->turn_on_rx( p_rx_channel );
			while( p_rx_channel->start_rx( p_rx_channel, THUWB_CHIP_START_RX_IMMEDIATE ) != THUWB_CHIP_SUCCESS );
		}
		mutexoff(saved_mask);
		
		uint16 rx_frame_len = 0;
		p_rx_channel->get_rx_length( p_rx_channel, ( uint32* )&rx_frame_len );

		if( rx_frame_len <= sizeof( node.rx_buf ) ) p_rx_channel->get_rx_data( p_rx_channel, (uint8*)&node.rx_buf, rx_frame_len, 0 );
		else return;	// Prevent too large rx frame write out of buffer - WM, 20231030.
		rand_rgrsp_frame_type_t rx_frame_type = rand_rgrsp_get_rx_frame_type( &node );
		
		if( rx_frame_len == sizeof( RandRgrspAFrame ) && ( rx_frame_type == RAND_RGRSP_AFRAME_ID_1 || rx_frame_type == RAND_RGRSP_AFRAME_ID_2 ) )
		{
			int64 rx_stamp = 0;
			p_rx_channel->get_rx_stamp( p_rx_channel, &rx_stamp );

			rand_rgrsp_update_rx_aframe_stamp( &node, rx_stamp, aframe_slot_id_allocs );
			rand_rgrsp_update_clkDrift( node.rx_buf.dev_id );	// Get relative clock drift upon recv 2nd aframe - WM, 20231026.

			if( ( BROADCAST_AOA_VAL != 1 ) || ( rand_rgrsp_get_rx_frame_type( &node ) != RAND_RGRSP_AFRAME_ID_2 ) )
			{
				// TODO : Using a list could be better when DEV's number is unknown.
				void* ptr = set_aframe_rx_stamp( &node, aframe_slot_id_allocs, rx_stamp );
				if( rand_rgrsp_get_tx_frame_type( &node ) == RAND_RGRSP_RFRAME_ID_1 )
				p_tx_channel->set_tx_data( p_tx_channel, ( uint8* )ptr, sizeof( rand_rgrsp_short_stamp_t ), ( uint8* )ptr - ( uint8* )&node.rframe_tx_buf );
				// NOTE : caution required here, as device may have already been in tx.
			}
			
			int16 pdoa_val = 0;
			p_rx_channel->get_rx_pdoa( p_rx_channel, ( int32* )&pdoa_val );

			if( uwb_config.pdoa1 != 0 && uwb_config.pdoa2 != 0 )
				rand_rgrsp_update_pdoa( &node, rf_channel, pdoa_val, uwb_config.pdoa1, uwb_config.pdoa2 );
			else
				rand_rgrsp_update_pdoa( &node, rf_channel, pdoa_val, PDOA_ADJ_1, PDOA_ADJ_2 );
			uwb_report_fillin_pdoa( SELECT_MSG_TYPE, rand_rgrsp_get_pdoa( &node, 1 ), 1, node.dev_id, node.rx_buf.dev_id );
			uwb_report_fillin_pdoa( SELECT_MSG_TYPE, rand_rgrsp_get_pdoa( &node, 2 ), 2, node.dev_id, node.rx_buf.dev_id );

			double azimuth = 0, elevation;
#if BROADCAST_AOA_VAL
			if( rand_rgrsp_get_azi_ele( &node, &azimuth, &elevation ) != -1 ){
				azimuth = rand_rgrsp_remap_azimuth( azimuth, ( void* )&uwb_config );
				uwb_report_fillin_aoa( SELECT_MSG_TYPE, node.dev_id, node.rx_buf.dev_id, (int16)azimuth, (int16)elevation );
			}
#else
			{
				aoa_event_t sample;
				sample.self_id = node.dev_id;
				sample.peer_id = node.rx_buf.dev_id;
				rand_rgrsp_aoa_capture(sample.peer_id, sample.pdoa1, sample.pdoa2);
				thumac_aoa_submit(&sample);
			}
#endif
			// rand_rgrsp_get_azi_ele( &node, &azimuth, &elevation );
			
//			if( azimuth != 0 ) 
//				azimuth = rand_rgrsp_remap_azimuth( azimuth, ( void* )&uwb_config );	// TODO : 20231117.
			
			// uwb_report_fillin_aoa( SELECT_MSG_TYPE, node.dev_id, node.rx_buf.dev_id, (int16)azimuth, (int16)elevation );

			if( ( BROADCAST_AOA_VAL == 1 ) && rand_rgrsp_get_rx_frame_type( &node ) == RAND_RGRSP_AFRAME_ID_2 )
			{
				if( azimuth != 0 )
				{
					void* ptr = rand_rgrsp_frame_set_aoa( &node, (int16)azimuth );
					if( rand_rgrsp_get_tx_frame_type( &node ) == RAND_RGRSP_RFRAME_ID_1 )
					p_tx_channel->set_tx_data( p_tx_channel, ( uint8* )ptr, sizeof( int16 ), ( uint8* )ptr - ( uint8* )&node.rframe_tx_buf );
				}
			}

			#if ( FLEX_REPORT_MODE == 1 )	// If 1, then aframe contains raw tx stamp - WM, 20230912.
			uwb_report_fillin_stamps( SELECT_MSG_TYPE, ( ( RandRgrspAFramePtr )&node.rx_buf )->aframe_flex_content.raw_tx_stamp, rx_stamp, node.dev_id, node.rx_buf.dev_id );
			#else	// If not 1, then aframe possibly contains comm pkg - WM, 20230912.
			rand_rgrsp_comm_parse( &node );
			#endif

			rand_rgrsp_update_sync( &node, aframe_slot_id_allocs, rframe_slot_id_allocs, rx_stamp );
			rand_rgrsp_sync_rx_frame_cnt( &node );
		}
		#ifdef LOW_BIT_RATE
		else if( rx_frame_len == ( sizeof( RandRgrspRFrame ) - ( RAND_RGRSP_SLOT_NUM - 1 ) * sizeof( rand_rgrsp_short_stamp_t ) ) && rx_frame_type == RAND_RGRSP_RFRAME_ID_1 )
		#else
		else if( rx_frame_len == sizeof( RandRgrspRFrame ) && rx_frame_type == RAND_RGRSP_RFRAME_ID_1 )    // Check if rx a rframe.
		#endif
		{
			// Get the range and the relative stamp slide - WM, 20231031.
			#ifdef LOW_BIT_RATE
			float dist = rand_rgrsp_update_range_and_stamp_slide_ss( &node, aframe_slot_id_allocs );
			#else
			#if ( BROADCAST_AOA_VAL == 0 )
			float dist = rand_rgrsp_update_range_and_stamp_slide_ds( &node, aframe_slot_id_allocs );
			#else
			float dist = rand_rgrsp_update_range_and_stamp_slide_ss( &node, aframe_slot_id_allocs );
			#endif
			#endif

			if( dist >= 80. )
			{
				dist = dist + 0.04;
			}
			else if( dist != 0 )
			{
				dist = 2.454e-5 * dist * dist + dist - 0.0987;
			}

			void* ptr = rand_rgrsp_frame_set_dist( &node, ( int16 )( dist * 100 ) );
			if( rand_rgrsp_get_tx_frame_type( &node ) == RAND_RGRSP_DFRAME_ID_1 )	// DFrame has already been write to chip tx buffer - WM, 20231030.
			{
				p_tx_channel->set_tx_data( p_tx_channel, ( uint8* )ptr, sizeof( int16 ), ( uint8* )ptr - ( uint8* )&node.dframe_tx_buf );
			}
			
			uwb_report_fillin_range( SELECT_MSG_TYPE, ( uint16 )( dist * 100 ), node.dev_id, node.rx_buf.dev_id );
			#if ( FLEX_REPORT_MODE == 2 )
			rand_rgrsp_dev_id_t dual_jump_dev_ids[ 2 ];
			float dual_jump_tdoas[ 2 ];
			rand_rgrsp_update_tdoa_forward_search( &node, dual_jump_dev_ids, dual_jump_tdoas, aframe_slot_id_allocs, 2 );
			if( dual_jump_dev_ids[ 0 ] ) uwb_report_fillin_tdoa( SELECT_MSG_TYPE, (int16)( dual_jump_tdoas[ 0 ] * 100 ), 1, node.dev_id, node.rx_buf.dev_id, dual_jump_dev_ids[ 0 ] );
			if( dual_jump_dev_ids[ 1 ] ) uwb_report_fillin_tdoa( SELECT_MSG_TYPE, (int16)( dual_jump_tdoas[ 1 ] * 100 ), 2, node.dev_id, node.rx_buf.dev_id, dual_jump_dev_ids[ 1 ] );
			rand_rgrsp_update_tdoa_backward_search( &node, dual_jump_dev_ids, dual_jump_tdoas, aframe_slot_id_allocs, 2 );
			if( dual_jump_dev_ids[ 0 ] ) uwb_report_fillin_tdoa( SELECT_MSG_TYPE, (int16)( dual_jump_tdoas[ 0 ] * 100 ), 3, node.dev_id, node.rx_buf.dev_id, dual_jump_dev_ids[ 0 ] );
			if( dual_jump_dev_ids[ 1 ] ) uwb_report_fillin_tdoa( SELECT_MSG_TYPE, (int16)( dual_jump_tdoas[ 1 ] * 100 ), 4, node.dev_id, node.rx_buf.dev_id, dual_jump_dev_ids[ 1 ] );

			#if ( BROADCAST_AOA_VAL == 1 )
			#ifndef LOW_BIT_RATE
			dual_jump_val = rand_rgrsp_frame_get_first_valid_aoa( &node, &target_dev_id, 1 );
			if( target_dev_id != 0 )
			uwb_report_fillin_pair_aoa( SELECT_MSG_TYPE, dual_jump_val, 1, node.dev_id, node.rx_buf.dev_id, target_dev_id );
			dual_jump_val = rand_rgrsp_frame_get_first_valid_aoa( &node, &target_dev_id, 2 );
			if( target_dev_id != 0 )
			uwb_report_fillin_pair_aoa( SELECT_MSG_TYPE, dual_jump_val, 2, node.dev_id, node.rx_buf.dev_id, target_dev_id );
			dual_jump_val = rand_rgrsp_frame_get_first_valid_aoa( &node, &target_dev_id, 3 );
			if( target_dev_id != 0 )
			uwb_report_fillin_pair_aoa( SELECT_MSG_TYPE, dual_jump_val, 3, node.dev_id, node.rx_buf.dev_id, target_dev_id );
			#endif
			#endif
			#endif
		}
		else if( rx_frame_len == sizeof( RandRgrspDFrame ) && rx_frame_type == RAND_RGRSP_DFRAME_ID_1 )
		{
			rand_rgrsp_dev_id_t i;
			for( i = 0; i < RAND_RGRSP_SLOT_NUM - 1; i++ )	// Pair's dist meas - WM, 20231031.
			{
				if( ( ( RandRgrspDFramePtr )&node.rx_buf )->dists[ i ] )
				{
					uwb_report_fillin_pair_range( SELECT_MSG_TYPE, node.rx_buf.dev_id, 
					( ( i + 1 ) >= node.rx_buf.dev_id ) ? ( i + 2 ) : ( i + 1 ),
					( ( RandRgrspDFramePtr )&node.rx_buf )->dists[ i ] );
				}
			}
		}
	}
//		else 
	if( node.state.in_capture == 1 )
	{
		uint16 rx_frame_len = 0;
		p_rx_channel->get_rx_length( p_rx_channel, ( uint32* )&rx_frame_len );
	
		int64 rx_stamp = 0;
		p_rx_channel->get_rx_stamp( p_rx_channel, &rx_stamp );
	
		if( rx_frame_len <= sizeof( node.rx_buf ) )
		{
			p_rx_channel->get_rx_data( p_rx_channel, (uint8*)&node.rx_buf, rx_frame_len, 0 );

			if( rand_rgrsp_get_rx_frame_type( &node ) == RAND_RGRSP_AFRAME_ID_1 || 
				rand_rgrsp_get_rx_frame_type( &node ) == RAND_RGRSP_AFRAME_ID_2 )
			{
				node.curr_spfrm_stamp = rx_stamp + 
				( RAND_RGRSP_AFRAME_NUM - aframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.rx_buf.dev_id ) ][ FROM_FRAMETYPE_TO_INDEX( rand_rgrsp_get_rx_frame_type( &node ) ) ] + 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US + 
				RAND_RGRSP_RFRAME_NUM * RAND_RGRSP_RFRAME_SLOT_DUR_US * TICK_PER_US + RAND_RGRSP_DFRAME_NUM * RAND_RGRSP_DFRAME_SLOT_DUR_US * TICK_PER_US + RAND_RGRSP_STRIP_DUR_US * TICK_PER_US;
				if( node.curr_spfrm_stamp >= TICK_MAX ) node.curr_spfrm_stamp -= TICK_MAX;
				
				memset( ( void* )&node.aframe_tx_buf, 0, sizeof( RandRgrspAFrame ) );	// TX stage is before aframe_1 - WM, 20231030.
				memset( ( void* )&node.rframe_tx_buf, 0, sizeof( RandRgrspRFrame ) );
				memset( ( void* )&node.dframe_tx_buf, 0, sizeof( RandRgrspDFrame ) );
				node.aframe_tx_buf.dev_id = node.dev_id;
				rand_rgrsp_set_tx_frame_type_cnt( &node, RAND_RGRSP_AFRAME_ID_1 );

				int64 tx_stamp = node.curr_spfrm_stamp + ( aframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ][ 0 ] - 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US;
				if( tx_stamp >= TICK_MAX ) tx_stamp -= TICK_MAX;
				tx_stamp >>= 9;
				tx_stamp <<= 1;

				#if ( FLEX_REPORT_MODE == 1 )
				set_aframe_tx_stamp( &node, aframe_slot_id_allocs, tx_stamp << 8, 1 );
				#else
				set_aframe_tx_stamp( &node, aframe_slot_id_allocs, tx_stamp << 8, 0 );
				rand_rgrsp_comm_get_one_package( &node.aframe_tx_buf.aframe_flex_content.comm_package );	// When restart ( or initializing ), UART input may already exist - WM, 20230913.
				#endif

				p_tx_channel->turn_on_tx( p_tx_channel );
				p_tx_channel->set_tx_data( p_tx_channel, ( uint8* )&node.aframe_tx_buf, sizeof( RandRgrspAFrame ), 0 );
				p_tx_channel->set_tx_length( p_tx_channel, sizeof( RandRgrspAFrame ) );
				p_tx_channel->set_delayed_tx_time( p_tx_channel, tx_stamp );
				if( start_tx_with_diag( THUWB_CHIP_START_TX_DELAYED, 0 ) != THUWB_CHIP_SUCCESS )
				{
					p_tx_channel->turn_off_tx( p_tx_channel );
					p_rx_channel->turn_on_rx( p_rx_channel );
					while( p_rx_channel->start_rx( p_rx_channel, THUWB_CHIP_START_RX_IMMEDIATE ) != THUWB_CHIP_SUCCESS );
				}
				else
				{
					node.state.in_capture = 0;
					p_rx_channel->set_preamble_timeout( p_rx_channel, 0 );
					rand_rgrsp_init_sync();
					rand_rgrsp_ranging_init( &node );
					rand_rgrsp_reset_frame_cnt( &node );
					rand_rgrsp_aoa_meas_init( &node );
				}
			}
			else if( rand_rgrsp_get_rx_frame_type( &node ) == RAND_RGRSP_RFRAME_ID_1 )
			{
				node.curr_spfrm_stamp = rx_stamp + 
				( RAND_RGRSP_RFRAME_NUM - rframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.rx_buf.dev_id ) ] + 1 ) * RAND_RGRSP_RFRAME_SLOT_DUR_US * TICK_PER_US + 
				RAND_RGRSP_DFRAME_NUM * RAND_RGRSP_DFRAME_SLOT_DUR_US * TICK_PER_US + RAND_RGRSP_STRIP_DUR_US * TICK_PER_US;
				if( node.curr_spfrm_stamp >= TICK_MAX ) node.curr_spfrm_stamp -= TICK_MAX;
				
				memset( ( void* )&node.aframe_tx_buf, 0, sizeof( RandRgrspAFrame ) );
				memset( ( void* )&node.rframe_tx_buf, 0, sizeof( RandRgrspRFrame ) );
				memset( ( void* )&node.dframe_tx_buf, 0, sizeof( RandRgrspDFrame ) );
				node.aframe_tx_buf.dev_id = node.dev_id;
				rand_rgrsp_set_tx_frame_type_cnt( &node, RAND_RGRSP_AFRAME_ID_1 );

				int64 tx_stamp = node.curr_spfrm_stamp + ( aframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ][ 0 ] - 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US;
				if( tx_stamp >= TICK_MAX ) tx_stamp -= TICK_MAX;
				tx_stamp >>= 9;
				tx_stamp <<= 1;

				#if ( FLEX_REPORT_MODE == 1 )
				set_aframe_tx_stamp( &node, aframe_slot_id_allocs, tx_stamp << 8, 1 );
				#else
				set_aframe_tx_stamp( &node, aframe_slot_id_allocs, tx_stamp << 8, 0 );
				rand_rgrsp_comm_get_one_package( &node.aframe_tx_buf.aframe_flex_content.comm_package );
				#endif

				// thuwb_chip.set_tx_data( ( uint8* )&node.aframe_tx_buf, sizeof( RandRgrspAFrame ), 0 );
				// thuwb_chip.set_tx_length( sizeof( RandRgrspAFrame ) );
				// thuwb_chip.set_delayed_trx_time( tx_stamp );
				// thuwb_chip.set_gpio(0xff);
				// if( thuwb_chip.start_tx( THUWB_CHIP_START_TX_DELAYED ) != THUWB_CHIP_SUCCESS )
				// {
				// 	thuwb_chip.set_gpio(0);
				// 	thuwb_chip.clear_status();
				// 	thuwb_chip.start_rx( THUWB_CHIP_START_RX_IMMEDIATE );
				// }
				// else
				// {
				// 	node.state.in_capture = 0;
				// 	thuwb_chip.set_preamble_timeout(0);
				// 	rand_rgrsp_init_sync();
				// 	rand_rgrsp_reset_frame_cnt( &node );
				// 	rand_rgrsp_ranging_init( &node );
				// 	rand_rgrsp_aoa_meas_init( &node );
				// }
				p_tx_channel->turn_on_tx( p_tx_channel );
				p_tx_channel->set_tx_data( p_tx_channel, ( uint8* )&node.aframe_tx_buf, sizeof( RandRgrspAFrame ), 0 );
				p_tx_channel->set_tx_length( p_tx_channel, sizeof( RandRgrspAFrame ) );
				p_tx_channel->set_delayed_tx_time( p_tx_channel, tx_stamp );
				if( start_tx_with_diag( THUWB_CHIP_START_TX_DELAYED, 0 ) != THUWB_CHIP_SUCCESS )
				{
					p_tx_channel->turn_off_tx( p_tx_channel );
					p_rx_channel->turn_on_rx( p_rx_channel );
					while( p_rx_channel->start_rx( p_rx_channel, THUWB_CHIP_START_RX_IMMEDIATE ) != THUWB_CHIP_SUCCESS );
				}
				else
				{
					node.state.in_capture = 0;
					p_rx_channel->set_preamble_timeout( p_rx_channel, 0 );
					rand_rgrsp_init_sync();
					rand_rgrsp_ranging_init( &node );
					rand_rgrsp_reset_frame_cnt( &node );
					rand_rgrsp_aoa_meas_init( &node );
				}
			}
			else if( rand_rgrsp_get_rx_frame_type( &node ) == RAND_RGRSP_DFRAME_ID_1 )
			{
				node.curr_spfrm_stamp = rx_stamp + 
				( RAND_RGRSP_DFRAME_NUM - dframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.rx_buf.dev_id ) ] + 1 ) * RAND_RGRSP_DFRAME_SLOT_DUR_US * TICK_PER_US + 
				RAND_RGRSP_STRIP_DUR_US * TICK_PER_US;
				if( node.curr_spfrm_stamp >= TICK_MAX ) node.curr_spfrm_stamp -= TICK_MAX;
				
				memset( ( void* )&node.aframe_tx_buf, 0, sizeof( RandRgrspAFrame ) );
				memset( ( void* )&node.rframe_tx_buf, 0, sizeof( RandRgrspRFrame ) );
				memset( ( void* )&node.dframe_tx_buf, 0, sizeof( RandRgrspDFrame ) );
				node.aframe_tx_buf.dev_id = node.dev_id;
				rand_rgrsp_set_tx_frame_type_cnt( &node, RAND_RGRSP_AFRAME_ID_1 );

				int64 tx_stamp = node.curr_spfrm_stamp + ( aframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ][ 0 ] - 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US;
				if( tx_stamp >= TICK_MAX ) tx_stamp -= TICK_MAX;
				tx_stamp >>= 9;
				tx_stamp <<= 1;

				#if ( FLEX_REPORT_MODE == 1 )
				set_aframe_tx_stamp( &node, aframe_slot_id_allocs, tx_stamp << 8, 1 );
				#else
				set_aframe_tx_stamp( &node, aframe_slot_id_allocs, tx_stamp << 8, 0 );
				rand_rgrsp_comm_get_one_package( &node.aframe_tx_buf.aframe_flex_content.comm_package );
				#endif

				// thuwb_chip.set_tx_data( ( uint8* )&node.aframe_tx_buf, sizeof( RandRgrspAFrame ), 0 );
				// thuwb_chip.set_tx_length( sizeof( RandRgrspAFrame ) );
				// thuwb_chip.set_delayed_trx_time( tx_stamp );
				// thuwb_chip.set_gpio(0xff);
				// if( thuwb_chip.start_tx( THUWB_CHIP_START_TX_DELAYED ) != THUWB_CHIP_SUCCESS )
				// {
				// 	thuwb_chip.set_gpio(0);
				// 	thuwb_chip.clear_status();
				// 	thuwb_chip.start_rx( THUWB_CHIP_START_RX_IMMEDIATE );
				// }
				// else
				// {
				// 	node.state.in_capture = 0;
				// 	thuwb_chip.set_preamble_timeout(0);
				// 	rand_rgrsp_init_sync();
				// 	rand_rgrsp_reset_frame_cnt( &node );
				// 	rand_rgrsp_ranging_init( &node );
				// 	rand_rgrsp_aoa_meas_init( &node );
				// }		
				p_tx_channel->turn_on_tx( p_tx_channel );
				p_tx_channel->set_tx_data( p_tx_channel, ( uint8* )&node.aframe_tx_buf, sizeof( RandRgrspAFrame ), 0 );
				p_tx_channel->set_tx_length( p_tx_channel, sizeof( RandRgrspAFrame ) );
				p_tx_channel->set_delayed_tx_time( p_tx_channel, tx_stamp );
				if( start_tx_with_diag( THUWB_CHIP_START_TX_DELAYED, 0 ) != THUWB_CHIP_SUCCESS )
				{
					p_tx_channel->turn_off_tx( p_tx_channel );
					p_rx_channel->turn_on_rx( p_rx_channel );
					while( p_rx_channel->start_rx( p_rx_channel, THUWB_CHIP_START_RX_IMMEDIATE ) != THUWB_CHIP_SUCCESS );
				}
				else
				{
					node.state.in_capture = 0;
					p_rx_channel->set_preamble_timeout( p_rx_channel, 0 );
					rand_rgrsp_init_sync();
					rand_rgrsp_ranging_init( &node );
					rand_rgrsp_reset_frame_cnt( &node );
					rand_rgrsp_aoa_meas_init( &node );
				}		
			}
			else
			{
				// thuwb_chip.clear_status();
				// thuwb_chip.start_rx( THUWB_CHIP_START_RX_IMMEDIATE );
				p_rx_channel->turn_on_rx( p_rx_channel );
				p_rx_channel->start_rx( p_rx_channel, THUWB_CHIP_START_RX_IMMEDIATE );
			}
		}
		else
		{
			// thuwb_chip.clear_status();
			// thuwb_chip.start_rx( THUWB_CHIP_START_RX_IMMEDIATE );
			p_rx_channel->turn_on_rx( p_rx_channel );
			p_rx_channel->start_rx( p_rx_channel, THUWB_CHIP_START_RX_IMMEDIATE );
		}
	}
}

extern thuwb_platform_timer_t thuwb_platform_timer;

void rand_rgrsp_timer_cb( void* handler_ptr, thuwb_platform_timer_event_t event_type, void* p_context )
{
    uint32_t timer_start_cycles = DWT->CYCCNT;
    uint32_t entry_late_ticks = 0;
    if (event_type == TIMER_CHANNEL0_MATCH) {
        NRF_TIMER_Type *timer_reg = ((nrf_drv_timer_t *)handler_ptr)->p_reg;
        /* Channel 2 is reserved for capture; CC0 holds this event's deadline. */
        timer_reg->TASKS_CAPTURE[2] = 1;
        entry_late_ticks = timer_reg->CC[2] - timer_reg->CC[0];
        if (entry_late_ticks > thumac_diag.max_timer0_entry_late_ticks)
            thumac_diag.max_timer0_entry_late_ticks = entry_late_ticks;
    }
    switch( event_type )
    {
    case TIMER_CHANNEL0_MATCH:
				thumac_diag.timer0_events++;
			
				if( thuwb_chip.check_status( THUWB_CHIP_STATUS_RX_SUCCESS | THUWB_CHIP_STATUS_RX_PHR_ERR | THUWB_CHIP_STATUS_RX_PSDU_ERR ) )	// Delay the tx to rx_cb - WM, 20231114.
				{
						node.state.need_tx = 1;
						node.state.in_tx = 0;
						node.state.in_capture = 0;
							thumac_diag.timer_rx_pending++;
						goto try_pause_timer;
				}
				else
				{
						p_rx_channel->stop_rx( p_rx_channel );
						p_rx_channel->turn_off_rx( p_rx_channel );
						p_tx_channel->turn_on_tx( p_tx_channel );
						uint32_t pre_tx_cycles = DWT->CYCCNT - timer_start_cycles;
                        uint32_t start_tx_cycles_start = DWT->CYCCNT;
                        thuwb_chip_ret_code_t tx_result = start_tx_with_diag( THUWB_CHIP_START_TX_DELAYED, 1 );
                        uint32_t start_tx_cycles = DWT->CYCCNT - start_tx_cycles_start;
                        if (pre_tx_cycles > thumac_diag.max_timer0_pre_tx_cycles)
                            thumac_diag.max_timer0_pre_tx_cycles = pre_tx_cycles;
                        if (start_tx_cycles > thumac_diag.max_timer0_start_tx_cycles)
                            thumac_diag.max_timer0_start_tx_cycles = start_tx_cycles;
						if( tx_result != THUWB_CHIP_SUCCESS )
						{
                            if (entry_late_ticks > thumac_diag.max_failed_entry_late_ticks)
                                thumac_diag.max_failed_entry_late_ticks = entry_late_ticks;
                            if (pre_tx_cycles > thumac_diag.max_failed_pre_tx_cycles)
                                thumac_diag.max_failed_pre_tx_cycles = pre_tx_cycles;
                            if (start_tx_cycles > thumac_diag.max_failed_start_tx_cycles)
                                thumac_diag.max_failed_start_tx_cycles = start_tx_cycles;
                            uint8_t tx_stage = rand_rgrsp_get_tx_frame_type(&node);
                            if (tx_stage >= RAND_RGRSP_AFRAME_ID_1 &&
                                tx_stage <= RAND_RGRSP_DFRAME_ID_1)
                                thumac_diag.failed_tx_stage_mask |= 1U << (tx_stage - 1U);
							int64 sys_time = 0;
							thuwb_chip.get_systime( &sys_time );
							p_tx_channel->turn_off_tx( p_tx_channel );
							p_rx_channel->turn_on_rx( p_rx_channel );
							p_rx_channel->set_preamble_timeout( p_rx_channel, ( 3 * RAND_RGRSP_SPFRM_DUR_US ) >> 3 );
							while( p_rx_channel->start_rx( p_rx_channel, THUWB_CHIP_START_RX_IMMEDIATE ) != THUWB_CHIP_SUCCESS ); // If TX failed, just start another RX.
							node.state.need_tx = 0;
							node.state.in_tx = 0;
							node.state.in_capture = 1;
							goto try_pause_timer;
						}
						else
						{
								node.state.need_tx = 0;
								node.state.in_capture = 0;
								node.state.in_tx = 1;
//								int64 sys_time = 0;
//								thuwb_chip.get_systime( &sys_time );
								goto try_pause_timer;
						}
				}

try_pause_timer:				
						//nrf_drv_timer_pause( thuwb_platform_timer.private );
				thuwb_platform_timer.pause( thuwb_platform_timer.private );
				
				break;
				
    case TIMER_CHANNEL1_MATCH:
				thumac_diag.timer1_events++;
				rand_rgrsp_ranging_renew( &node );
				rand_rgrsp_aoa_meas_next_spfrm( &node );
				uwb_report_fillin_framenum( SELECT_MSG_TYPE, rand_rgrsp_get_frame_cnt( &node ) );
				uwb_report_fillin_self_devid( SELECT_MSG_TYPE, node.dev_id );
				uwb_report_mark_ready();
					thumac_diag.superframes++;
				//rand_rgrsp_comm_remove_old_pkgbuf( &node );

				uint32_t frame_cnt_4pps = rand_rgrsp_get_frame_cnt( &node );
				if(frame_cnt_4pps % 10 == 0)
				{
					//nrf_gpio_pin_set(IO1_CPU_PPS_OUT);
					//nrf_gpio_pin_set(IO2_CPU_PPS_OUT);
				}
				if(frame_cnt_4pps % 10 == 1)
				{
					//nrf_gpio_pin_clear(IO1_CPU_PPS_OUT);
					//nrf_gpio_pin_clear(IO2_CPU_PPS_OUT);
				}


stop_using_this_threshold:
				thuwb_platform_timer.stop( thuwb_platform_timer.private, 1 );
				break;
    default:
        break;
    }
    if (event_type == TIMER_CHANNEL0_MATCH || event_type == TIMER_CHANNEL1_MATCH) {
        uint32_t cycles = DWT->CYCCNT - timer_start_cycles;
        thumac_profile_record(event_type == TIMER_CHANNEL0_MATCH ?
                              &thumac_profile.timer0 : &thumac_profile.timer1,
                              cycles, 0);
        if (event_type == TIMER_CHANNEL0_MATCH) {
            if (cycles > thumac_diag.max_timer0_cycles)
                thumac_diag.max_timer0_cycles = cycles;
        }
    }
}

static void rand_rgrsp_tx_ok_cb( const void* cb_data )
{
    thumac_diag.tx_ok++;
	UBaseType_t saved_mask = mutexon();
	p_tx_channel->turn_off_tx( p_tx_channel );
    node.state.in_tx = 0;
	p_rx_channel->turn_on_rx( p_rx_channel );
	p_rx_channel->start_rx( p_rx_channel, THUWB_CHIP_START_RX_IMMEDIATE );
    mutexoff(saved_mask);

    uint32 timer_count_us;

	// Use tx buffer in node to distinguish tx stage - WM, 20231030.
    if( rand_rgrsp_get_tx_frame_type( &node ) == RAND_RGRSP_AFRAME_ID_1 )
    {
		switch_rf_channel_to( 2 );

        timer_count_us =
        ( aframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ][ 1 ] - aframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ][ 0 ] ) * RAND_RGRSP_AFRAME_SLOT_DUR_US - 
        RAND_RGRSP_TX_PRE_DUR_US_A2;

		// nrf_drv_timer_resume( thuwb_platform_timer.private );
		// nrf_drv_timer_clear( thuwb_platform_timer.private ); 
        // uint32 timer_count_tick = nrf_drv_timer_us_to_ticks( thuwb_platform_timer.private, timer_count_us );
        // nrf_drv_timer_compare( thuwb_platform_timer.private, NRF_TIMER_CC_CHANNEL0, timer_count_tick, true );
        // nrf_drv_timer_enable( thuwb_platform_timer.private );
		// nrf_drv_timer_resume( thuwb_platform_timer.private ); 
		thuwb_platform_timer.resume( thuwb_platform_timer.private );
		// nrf_drv_timer_clear( thuwb_platform_timer.private ); 
		thuwb_platform_timer.clear( thuwb_platform_timer.private );
        // uint32 timer_count_tick = nrf_drv_timer_us_to_ticks( thuwb_platform_timer.private, timer_count_us );	
		uint32_t timer_count_tick = thuwb_platform_timer.us_to_tick( thuwb_platform_timer.private, timer_count_us );
        // nrf_drv_timer_compare( thuwb_platform_timer.private, NRF_TIMER_CC_CHANNEL0, timer_count_tick, true ); 
		thuwb_platform_timer.setup( thuwb_platform_timer.private, 0, timer_count_tick );
        // nrf_drv_timer_enable( thuwb_platform_timer.private );	
		thuwb_platform_timer.start( thuwb_platform_timer.private );

		node.aframe_tx_buf.dev_id = node.dev_id;
		rand_rgrsp_set_tx_frame_type_cnt( &node, RAND_RGRSP_AFRAME_ID_2 );

        int64 tx_stamp = node.curr_spfrm_stamp + ( aframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ][ 1 ] - 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US;
        if( tx_stamp >= TICK_MAX ) tx_stamp -= TICK_MAX;
        tx_stamp >>= 9;
        tx_stamp <<= 1;

		#if ( FLEX_REPORT_MODE == 1 )
		set_aframe_tx_stamp( &node, aframe_slot_id_allocs, tx_stamp << 8, 1 );
		#else
		set_aframe_tx_stamp( &node, aframe_slot_id_allocs, tx_stamp << 8, 0 );
		rand_rgrsp_comm_get_one_package( &node.aframe_tx_buf.aframe_flex_content.comm_package );	// If no need to send raw tx stamp, then the same tx-content is occpuied by comm pkg - WM, 20230913.
		#endif

		// Set for the next tx - WM, 20231114.
		// Note that the tx_channel can still be configured after turn off - WM, 20231114.
		p_tx_channel->set_tx_data( p_tx_channel, ( uint8* )&node.aframe_tx_buf, sizeof( RandRgrspAFrame ), 0 );
        p_tx_channel->set_delayed_tx_time( p_tx_channel, tx_stamp );
		p_tx_channel->set_tx_length( p_tx_channel, sizeof( RandRgrspAFrame ) );

		// Get curr tx statistics - WM, 20231114.
        tx_stamp = 0;
		p_tx_channel->get_tx_stamp( p_tx_channel, &tx_stamp );
		rand_rgrsp_update_tx_aframe_stamp( &node, RAND_RGRSP_AFRAME_ID_1, tx_stamp );
    }
    else if( rand_rgrsp_get_tx_frame_type( &node ) == RAND_RGRSP_AFRAME_ID_2 )
    {
		switch_rf_channel_to( 1 );

        uint32 timer_count_us = 
        ( ( RAND_RGRSP_AFRAME_NUM - aframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ][ 1 ] + 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US +
        ( rframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ] - 1 ) * RAND_RGRSP_RFRAME_SLOT_DUR_US ) - 
        RAND_RGRSP_TX_PRE_DUR_US_R1;

		// nrf_drv_timer_resume( thuwb_platform_timer.private ); 
		thuwb_platform_timer.resume( thuwb_platform_timer.private );
		// nrf_drv_timer_clear( thuwb_platform_timer.private ); 
		thuwb_platform_timer.clear( thuwb_platform_timer.private );
        // uint32 timer_count_tick = nrf_drv_timer_us_to_ticks( thuwb_platform_timer.private, timer_count_us );	
		uint32_t timer_count_tick = thuwb_platform_timer.us_to_tick( thuwb_platform_timer.private, timer_count_us );
        // nrf_drv_timer_compare( thuwb_platform_timer.private, NRF_TIMER_CC_CHANNEL0, timer_count_tick, true ); 
		thuwb_platform_timer.setup( thuwb_platform_timer.private, 0, timer_count_tick );
        // nrf_drv_timer_enable( thuwb_platform_timer.private );	
		thuwb_platform_timer.start( thuwb_platform_timer.private );

		memset( ( void* )&node.aframe_tx_buf, 0, sizeof( RandRgrspAFrame ) );	// Set zero to indicate the tx stage of the node - WM, 20231030.
		node.rframe_tx_buf.dev_id = node.dev_id;
		rand_rgrsp_set_tx_frame_type_cnt( &node, RAND_RGRSP_RFRAME_ID_1 );
		p_tx_channel->set_tx_data( p_tx_channel, ( uint8* )&node.rframe_tx_buf, sizeof( RandRgrspRFrame ), 0 );

        int64 tx_stamp = node.curr_spfrm_stamp + 
        ( RAND_RGRSP_AFRAME_NUM * RAND_RGRSP_AFRAME_SLOT_DUR_US + ( rframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ] - 1 ) * RAND_RGRSP_RFRAME_SLOT_DUR_US ) * TICK_PER_US;
        if( tx_stamp >= TICK_MAX ) tx_stamp -= TICK_MAX;
        tx_stamp >>= 9;
        tx_stamp <<= 1;
        p_tx_channel->set_delayed_tx_time( p_tx_channel, tx_stamp );
				
		#ifdef LOW_BIT_RATE
		p_tx_channel->set_tx_length( p_tx_channel, sizeof( RandRgrspRFrame ) - ( RAND_RGRSP_SLOT_NUM - 1 ) * sizeof( rand_rgrsp_short_stamp_t ) );
		#else
		p_tx_channel->set_tx_length( p_tx_channel, sizeof( RandRgrspRFrame ) );
		#endif

        tx_stamp = 0;
		p_tx_channel->get_tx_stamp( p_tx_channel, &tx_stamp );
		rand_rgrsp_update_tx_aframe_stamp( &node, RAND_RGRSP_AFRAME_ID_2, tx_stamp );
    }
	else if( rand_rgrsp_get_tx_frame_type( &node ) == RAND_RGRSP_RFRAME_ID_1 )
	{
		uint32 timer_count_us = 
		( RAND_RGRSP_RFRAME_NUM - rframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ] + 1 ) * RAND_RGRSP_RFRAME_SLOT_DUR_US + 
		( dframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ] - 1 ) * RAND_RGRSP_DFRAME_SLOT_DUR_US - 
		RAND_RGRSP_TX_PRE_DUR_US_D1;

		// nrf_drv_timer_resume( thuwb_platform_timer.private );
		// nrf_drv_timer_clear( thuwb_platform_timer.private );
		// uint32 timer_count_tick = nrf_drv_timer_us_to_ticks( thuwb_platform_timer.private, timer_count_us );
		// nrf_drv_timer_compare( thuwb_platform_timer.private, NRF_TIMER_CC_CHANNEL0, timer_count_tick, true );
		// nrf_drv_timer_enable( thuwb_platform_timer.private );
		// nrf_drv_timer_resume( thuwb_platform_timer.private ); 
		thuwb_platform_timer.resume( thuwb_platform_timer.private );
		// nrf_drv_timer_clear( thuwb_platform_timer.private ); 
		thuwb_platform_timer.clear( thuwb_platform_timer.private );
        // uint32 timer_count_tick = nrf_drv_timer_us_to_ticks( thuwb_platform_timer.private, timer_count_us );	
		uint32_t timer_count_tick = thuwb_platform_timer.us_to_tick( thuwb_platform_timer.private, timer_count_us );
        // nrf_drv_timer_compare( thuwb_platform_timer.private, NRF_TIMER_CC_CHANNEL0, timer_count_tick, true ); 
		thuwb_platform_timer.setup( thuwb_platform_timer.private, 0, timer_count_tick );
        // nrf_drv_timer_enable( thuwb_platform_timer.private );	
		thuwb_platform_timer.start( thuwb_platform_timer.private );

		// Send the frame head & dist measured till now to chip tx buffer - WM, 20231030.
		memset( ( void* )&node.rframe_tx_buf, 0, sizeof( RandRgrspRFrame ) );
		node.dframe_tx_buf.dev_id = node.dev_id;
		rand_rgrsp_set_tx_frame_type_cnt( &node, RAND_RGRSP_DFRAME_ID_1 );
		p_tx_channel->set_tx_data( p_tx_channel, ( uint8* )&node.dframe_tx_buf, sizeof( RandRgrspDFrame ), 0 );

		int64 tx_stamp = node.curr_spfrm_stamp + 
		( RAND_RGRSP_AFRAME_NUM * RAND_RGRSP_AFRAME_SLOT_DUR_US + RAND_RGRSP_RFRAME_NUM * RAND_RGRSP_RFRAME_SLOT_DUR_US + 
		( dframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ] - 1 ) * RAND_RGRSP_DFRAME_SLOT_DUR_US ) * TICK_PER_US;
		if( tx_stamp >= TICK_MAX ) tx_stamp -= TICK_MAX;
		tx_stamp >>= 9;
		tx_stamp <<= 1;
		p_tx_channel->set_delayed_tx_time( p_tx_channel, tx_stamp );
		p_tx_channel->set_tx_length( p_tx_channel, sizeof( RandRgrspDFrame ) );
	}
    else if( rand_rgrsp_get_tx_frame_type( &node ) == RAND_RGRSP_DFRAME_ID_1 )
    {			
		// node.stamp_slip = rand_rgrsp_calc_sync();
		node.stamp_slip = rand_rgrsp_update_total_stamp_slide();	// At this time all rframe have been recv - WM, 20231031.
			
        uint32 timer_count_us0 = 
        ( aframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ][ 0 ] - 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US + 
        ( RAND_RGRSP_DFRAME_NUM - dframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ] + 1 ) * RAND_RGRSP_DFRAME_SLOT_DUR_US +
        RAND_RGRSP_STRIP_DUR_US + ( node.stamp_slip >> 16 ) - RAND_RGRSP_TX_PRE_DUR_US_A1;
			
		uint32 timer_count_us1 = timer_count_us0 - ( aframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ][ 0 ] - 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US - 
		( RAND_RGRSP_STRIP_DUR_US >> 2 ) - ( RAND_RGRSP_STRIP_DUR_US >> 1 );	// Start upload meas to host at 1/4 strip period - WM, 20231030. TODO : UART RATE.

		// nrf_drv_timer_resume( thuwb_platform_timer.private );
		// nrf_drv_timer_clear( thuwb_platform_timer.private );
		// uint32 timer_count_tick0 = nrf_drv_timer_us_to_ticks( thuwb_platform_timer.private, timer_count_us0 );
		// uint32 timer_count_tick1 = nrf_drv_timer_us_to_ticks( thuwb_platform_timer.private, timer_count_us1 );
		// nrf_drv_timer_compare( thuwb_platform_timer.private, NRF_TIMER_CC_CHANNEL1, timer_count_tick1, true );
        // nrf_drv_timer_compare( thuwb_platform_timer.private, NRF_TIMER_CC_CHANNEL0, timer_count_tick0, true );
		// nrf_drv_timer_resume( thuwb_platform_timer.private ); 
		thuwb_platform_timer.resume( thuwb_platform_timer.private );
		// nrf_drv_timer_clear( thuwb_platform_timer.private ); 
		thuwb_platform_timer.clear( thuwb_platform_timer.private );
        // uint32 timer_count_tick = nrf_drv_timer_us_to_ticks( thuwb_platform_timer.private, timer_count_us );	
		uint32_t timer_count_tick0 = thuwb_platform_timer.us_to_tick( thuwb_platform_timer.private, timer_count_us0 );
		uint32_t timer_count_tick1 = thuwb_platform_timer.us_to_tick( thuwb_platform_timer.private, timer_count_us1 );
        // nrf_drv_timer_compare( thuwb_platform_timer.private, NRF_TIMER_CC_CHANNEL0, timer_count_tick, true ); 
		thuwb_platform_timer.setup( thuwb_platform_timer.private, 0, timer_count_tick0 );
		thuwb_platform_timer.setup( thuwb_platform_timer.private, 1, timer_count_tick1 );
        // nrf_drv_timer_enable( thuwb_platform_timer.private );	
		thuwb_platform_timer.start( thuwb_platform_timer.private );
				
        nrf_drv_timer_enable( thuwb_platform_timer.private );
				
		rand_rgrsp_update_frame_cnt( &node );
		node.aframe_tx_buf.dev_id = node.dev_id;
		rand_rgrsp_set_tx_frame_type_cnt( &node, RAND_RGRSP_AFRAME_ID_1 );
        memset( ( void* )&node.dframe_tx_buf, 0, sizeof( RandRgrspRFrame ) );	// Clear dist rec and indicate the dframe tx stage has been passed - WM, 20231101.

		rand_rgrsp_init_sync();

        node.curr_spfrm_stamp += 
		( 1*node.stamp_slip + 
		RAND_RGRSP_AFRAME_NUM * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US + 
		RAND_RGRSP_RFRAME_NUM * RAND_RGRSP_RFRAME_SLOT_DUR_US * TICK_PER_US + 
		RAND_RGRSP_DFRAME_NUM * RAND_RGRSP_DFRAME_SLOT_DUR_US * TICK_PER_US + 
		RAND_RGRSP_STRIP_DUR_US * TICK_PER_US );
        if( node.curr_spfrm_stamp >= TICK_MAX ) node.curr_spfrm_stamp -= TICK_MAX;

        int64 tx_stamp = node.curr_spfrm_stamp + ( aframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ][ 0 ] - 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US;
        if( tx_stamp >= TICK_MAX ) tx_stamp -= TICK_MAX;
        tx_stamp >>= 9;
        tx_stamp <<= 1;

		#if ( FLEX_REPORT_MODE == 1 )
		set_aframe_tx_stamp( &node, aframe_slot_id_allocs, tx_stamp << 8, 1 );	// If raw tx stamp is required, then fill aframe with it - WM, 20230913.
		#else
		set_aframe_tx_stamp( &node, aframe_slot_id_allocs, tx_stamp << 8, 0 );
		rand_rgrsp_comm_get_one_package( &node.aframe_tx_buf.aframe_flex_content.comm_package );
		#endif

		p_tx_channel->set_tx_data( p_tx_channel, ( uint8* )&node.aframe_tx_buf, sizeof( RandRgrspAFrame ), 0 );
        p_tx_channel->set_delayed_tx_time( p_tx_channel, tx_stamp );
		p_tx_channel->set_tx_length( p_tx_channel, sizeof( RandRgrspAFrame ) );
    }
		
		feed_wdt_user();	// Feed watch dog in tx ok callback, in case of running into exceptions - WM, 20231125.
}

static void rand_rgrsp_rx_err_cb( const void* cb_data )
{
    thumac_diag.rx_errors++;
	UBaseType_t saved_mask = mutexon();
	p_rx_channel->turn_off_rx( p_rx_channel );
	mutexoff(saved_mask);

	if( node.state.need_tx )
	{
			p_tx_channel->turn_on_tx( p_tx_channel );
			if( start_tx_with_diag( THUWB_CHIP_START_TX_DELAYED, 0 ) != THUWB_CHIP_SUCCESS )
			{
				p_tx_channel->turn_off_tx( p_tx_channel );
				int64 rx_stamp = 0;
				int64 sys_time = 0;
				thuwb_chip.get_systime( &sys_time );
				p_rx_channel->turn_on_rx( p_rx_channel );
				p_rx_channel->set_preamble_timeout( p_rx_channel, ( 3 * RAND_RGRSP_SPFRM_DUR_US ) >> 3 );
				while( p_rx_channel->start_rx( p_rx_channel, THUWB_CHIP_START_RX_IMMEDIATE ) != THUWB_CHIP_SUCCESS );   // If TX failed, just start another RX.
				node.state.in_capture = 1;
				node.state.in_tx = 0;
				node.state.need_tx = 0;
				return;
			}
			else
			{
					node.state.in_capture = 0;
					node.state.in_tx = 1;
					node.state.need_tx = 0;
			}
	}

    saved_mask = mutexon();
    if( !node.state.in_tx )
    {
		p_rx_channel->turn_on_rx( p_rx_channel );
		while( p_rx_channel->start_rx( p_rx_channel, THUWB_CHIP_START_RX_IMMEDIATE ) != THUWB_CHIP_SUCCESS );
    }
    mutexoff(saved_mask);
}

static void rand_rgrsp_rx_to_cb( const void* cb_data ) 
{
	thumac_diag.rx_timeouts++;
	// Timer intr cannnot occur along with rx timeout intr - WM, 20231114.
	p_rx_channel->turn_off_rx( p_rx_channel );

	// If no frame recv, then just start tx based on self clock - WM, 20231030.
	int64 sys_time = 0;
	thuwb_chip.get_systime( &sys_time );
	node.curr_spfrm_stamp = ( sys_time ) + RAND_RGRSP_AFRAME_NUM * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US + 
							RAND_RGRSP_RFRAME_NUM * RAND_RGRSP_RFRAME_SLOT_DUR_US * TICK_PER_US + 
							RAND_RGRSP_DFRAME_NUM * RAND_RGRSP_DFRAME_SLOT_DUR_US * TICK_PER_US + 
							RAND_RGRSP_STRIP_DUR_US * TICK_PER_US;
	if( node.curr_spfrm_stamp >= TICK_MAX ) node.curr_spfrm_stamp -= TICK_MAX;
	
	memset( ( void* )&node.aframe_tx_buf, 0, sizeof( RandRgrspAFrame ) );
	memset( ( void* )&node.rframe_tx_buf, 0, sizeof( RandRgrspRFrame ) );
	memset( ( void* )&node.dframe_tx_buf, 0, sizeof( RandRgrspDFrame ) );
	node.aframe_tx_buf.dev_id = node.dev_id;

	rand_rgrsp_set_tx_frame_type_cnt( &node, RAND_RGRSP_AFRAME_ID_1 );

	int64 tx_stamp = node.curr_spfrm_stamp + ( aframe_slot_id_allocs[ FROM_DEVID_TO_INDEX( node.dev_id ) ][ 0 ] - 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US;
	if( tx_stamp >= TICK_MAX ) tx_stamp -= TICK_MAX;
	tx_stamp >>= 9;
	tx_stamp <<= 1;

	#if ( FLEX_REPORT_MODE == 1 )
	set_aframe_tx_stamp( &node, aframe_slot_id_allocs, tx_stamp << 8, 1 );
	#else
	set_aframe_tx_stamp( &node, aframe_slot_id_allocs, tx_stamp << 8, 0 );
	rand_rgrsp_comm_get_one_package( &node.aframe_tx_buf.aframe_flex_content.comm_package );	// In case of restart ( or initializing ), there could be UART input - WM, 20230913.
	#endif

	p_tx_channel->turn_on_tx( p_tx_channel );
	
	p_tx_channel->set_tx_data( p_tx_channel, ( uint8* )&node.aframe_tx_buf, sizeof( RandRgrspAFrame ), 0 );
	p_tx_channel->set_tx_length( p_tx_channel, sizeof( RandRgrspAFrame ) );
	p_tx_channel->set_delayed_tx_time( p_tx_channel, tx_stamp );
	if( start_tx_with_diag( THUWB_CHIP_START_TX_DELAYED, 0 ) != THUWB_CHIP_SUCCESS )
	{
		p_tx_channel->turn_off_tx( p_tx_channel );
		p_rx_channel->turn_on_rx( p_rx_channel );
		p_rx_channel->set_preamble_timeout( p_rx_channel, ( 3 * RAND_RGRSP_SPFRM_DUR_US ) >> 3 );
		while( p_rx_channel->start_rx( p_rx_channel, THUWB_CHIP_START_RX_IMMEDIATE ) != THUWB_CHIP_SUCCESS );
	}
	else
	{
		rand_rgrsp_init_sync();
		rand_rgrsp_ranging_init( &node );
		rand_rgrsp_aoa_meas_init( &node );
		rand_rgrsp_reset_frame_cnt( &node );
		p_rx_channel->set_preamble_timeout( p_rx_channel, 0 );
		node.state.in_capture = 0;
	}
}

void rand_rgrsp_init_timer( nrf_drv_timer_t* timer_ptr ) 
{
    uint32 err_code;
    nrf_drv_timer_config_t timer_cfg = NRF_DRV_TIMER_DEFAULT_CONFIG;
	timer_cfg.interrupt_priority = 5;
    err_code = nrf_drv_timer_init( timer_ptr, &timer_cfg, rand_rgrsp_timer_cb);
    APP_ERROR_CHECK(err_code);
    nrf_timer_ptr = timer_ptr;
}

void rand_rgrsp_start( rand_rgrsp_dev_id_t dev_id )
{	
    node.dev_id = dev_id;
    node.curr_spfrm_stamp = 0;
    node.stamp_slip = 0;
    memset( ( void* )&node.rx_buf, 0, sizeof( node.rx_buf ) );
    memset( ( void* )&node.aframe_tx_buf, 0, sizeof( node.aframe_tx_buf ) );	// TX stage is before aframe1 yet - WM, 20231030.
	memset( ( void* )&node.rframe_tx_buf, 0, sizeof( node.rframe_tx_buf ) );
	memset( ( void* )&node.dframe_tx_buf, 0, sizeof( node.dframe_tx_buf ) );
    node.state.in_tx = 0;
	node.state.in_capture = 1;
	node.state.need_tx = 0;

    uint32 err_code;

	p_tx_channel = thuwb_chip.get_available_tx_channel();
	p_rx_channel = thuwb_chip.get_available_rx_channel();
	if( !p_tx_channel || !p_rx_channel ) return;

    /*dw3000 callback function setting*/   
    // dwt_setcallbacks(&rand_rgrsp_tx_ok_cb, &rand_rgrsp_rx_ok_cb, &rand_rgrsp_rx_to_cb, &rand_rgrsp_rx_err_cb, NULL, NULL);
	thuwb_chip.set_tx_ok_cb( &rand_rgrsp_tx_ok_cb );
	thuwb_chip.set_rx_ok_cb( &rand_rgrsp_rx_ok_cb );
	thuwb_chip.set_rx_to_cb( &rand_rgrsp_rx_to_cb );
	thuwb_chip.set_rx_err_cb( &rand_rgrsp_rx_err_cb );

	rand_rgrsp_init_sync();
	rand_rgrsp_ranging_init( &node );
	rand_rgrsp_aoa_meas_init( &node );
	rand_rgrsp_reset_frame_cnt( &node );
	
	p_rx_channel->turn_on_rx( p_rx_channel );
	p_rx_channel->set_preamble_timeout( p_rx_channel, ( 3 * RAND_RGRSP_SPFRM_DUR_US ) >> 3 );
	if( p_rx_channel->start_rx( p_rx_channel, THUWB_CHIP_START_RX_IMMEDIATE ) != THUWB_CHIP_SUCCESS )
	{
		p_rx_channel->turn_off_rx( p_rx_channel );
		return;
	}
}
