#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>

#include "nrf_drv_timer.h"
#include "nrf_drv_uart.h"
#include "nrf_delay.h"

#include "deca_device_api.h"
#include "deca_vals.h"

#include "exti.h"
#include "uart.h"
#include "rtc.h"

#include "rand_rg_type.h"

#include "uwb_report.h"

#include "port_fs.h"

#define RAND_RG_SPFRM_DUR_US            ( RAND_RG_FRAME_DUR_US * RAND_RG_SLOT_NUM )
#define RAND_RG_SPECIFIC_DEVID          1

#ifdef LOW_BIT_RATE
#define RAND_RG_TX_PRE_DUR_US           900
#else
#define RAND_RG_TX_PRE_DUR_US           600
#endif

#define UNSYNC_TH												100

static volatile RandRgNodeProxy node = { 0 };
static uint8 rf_channel = 1;
static RandRgPositioning positioning = { 0 };
static RandRgSyncing syncing = { 0 };
static uint8 unsync_count = 0;
static nrf_drv_timer_t* nrf_timer_ptr = NULL;
static int64 last_stamp_slide = 0;

uint8 aframe_allocs[ RAND_RG_SLOT_NUM ] = { 1, 2, 3, 4, 5 };

static int16 pdoa_to_aoa( int16 pdoa1, int16 pdoa2 )
{
	if( pdoa1 == 0 || pdoa2 == 0 ) return 0;
	
	// pdoa1 += PDOA_ADJ_1;
	// pdoa2 += PDOA_ADJ_2;
	
//	if( pdoa1 > 6434 ) pdoa1 -= 12868;
//	if( pdoa1 < -6434 ) pdoa1 += 12868;
//	if( pdoa2 > 6434 ) pdoa2 -= 12868;
//	if( pdoa2 < -6434 ) pdoa2 += 12868;
	
	int16 aoa = -180 + (atan2(sqrt(3) * (double)pdoa1, 2 * (double)pdoa2 - (double)pdoa1))/3.1415926535*180;
	if( aoa < -180 ) aoa += 360;
	if( aoa > 180 ) aoa -= 360;
	
	return aoa;
}

static void switch_rf_channel_to( uint8 ch )
{
    if( ch == 2 ) {
        VC1_L;     /* VC1 output low level */ 
        VC2_H;     /* VC2 output high level */ 
    } else {
        VC1_H;     /* VC1 output high level */ 
        VC2_L;     /* VC2 output low level */ 
    }
}

static void mutexon()
{
    __ASM("CPSID  I");
}

static void mutexoff()
{
    __ASM("CPSIE  I");
}

static void reset_syncing_statistics( RandRgNodeProxyPtr node_ptr, RandRgSyncingPtr syncing_ptr )
{
    if( !node_ptr || !syncing_ptr ) return;
    memset( ( void* )syncing_ptr, 0, sizeof( RandRgSyncing ) );
    if( node_ptr->dev_id != RAND_RG_SPECIFIC_DEVID ) syncing_ptr->valid_cnt = 1;
}

static void update_syncing_statistics_upon_rx( RandRgNodeProxyPtr node_ptr, RandRgSyncingPtr syncing_ptr, int64 rx_stamp, uint8 aframe_allocs[] )
{
    if( !node_ptr || !syncing_ptr ) return;

    if( node_ptr->rx_buf.dev_id != RAND_RG_SPECIFIC_DEVID )
    {
        if( aframe_allocs[ node_ptr->dev_id - 1 ] < aframe_allocs[ node_ptr->rx_buf.dev_id - 1 ] ) rx_stamp = stamp_add( rx_stamp, RAND_RG_SPFRM_DUR_US * TICK_PER_US );
        syncing_ptr->stamp_slides[ node_ptr->rx_buf.dev_id - 1 ] = stamp_minus( rx_stamp, 
        stamp_add( node_ptr->curr_spfrm_stamp, ( aframe_allocs[ node_ptr->rx_buf.dev_id - 1 ] - 1 ) * RAND_RG_FRAME_DUR_US * TICK_PER_US ) );
        double next_final_stamp_slide = syncing_ptr->final_stamp_slide;
        next_final_stamp_slide = ( next_final_stamp_slide * syncing_ptr->valid_cnt + syncing_ptr->stamp_slides[ node_ptr->rx_buf.dev_id - 1 ] ) / ( ++syncing_ptr->valid_cnt );
        syncing_ptr->final_stamp_slide = next_final_stamp_slide;
    }
}

static void reset_positioning_statistics( RandRgNodeProxyPtr node_ptr, RandRgPositioningPtr positioning_ptr )
{
    if( !node_ptr || !positioning_ptr ) return;
    memset( ( void* )positioning_ptr, 0, sizeof( RandRgPositioning ) );
}

static void update_positioning_statistics_upon_tx( RandRgNodeProxyPtr node_ptr, RandRgPositioningPtr positioning_ptr, int64 tx_stamp )
{
    if( !node_ptr || !positioning_ptr ) return;

    positioning_ptr->tx_stamps[ node_ptr->dev_id - 1 ] = tx_stamp;
}

static void update_positioning_statistics_upon_rx( RandRgNodeProxyPtr node_ptr, RandRgPositioningPtr positioning_ptr, int64 rx_stamp, int16 pdoa_val, uint8 rf_channel )
{
	if( !node_ptr || !positioning_ptr || !node_ptr->rx_buf.dev_id ) return;

    int64 tx_stamp = 0;
    memcpy( ( void* )&tx_stamp, ( void* )&node_ptr->rx_buf.frame_content[ 0 ], 5 * sizeof( uint8 ) );

    int64 pair_rx_stamp = 0;
    if( node_ptr->dev_id == RAND_RG_SPECIFIC_DEVID && node_ptr->rx_buf.dev_id != RAND_RG_SPECIFIC_DEVID )
        memcpy( ( void* )&pair_rx_stamp, ( void* )&node_ptr->rx_buf.frame_content[ 20 ], 5 * sizeof( uint8 ) );
    else if( node_ptr->dev_id != RAND_RG_SPECIFIC_DEVID && node_ptr->rx_buf.dev_id == RAND_RG_SPECIFIC_DEVID )
        memcpy( ( void* )&pair_rx_stamp, ( void* )&node_ptr->rx_buf.frame_content[ 5 * ( node_ptr->dev_id - node_ptr->rx_buf.dev_id ) ], 5 * sizeof( uint8 ) );

    if( ( positioning_ptr->frame_cnt[ node_ptr->rx_buf.dev_id - 1 ] + 1 ) == node_ptr->rx_buf.frame_info && pair_rx_stamp != 0 )
    {
        int64 pair_round = stamp_minus( pair_rx_stamp, positioning_ptr->tx_stamps[ node_ptr->rx_buf.dev_id - 1 ] );
        int64 self_reply = stamp_minus( positioning_ptr->tx_stamps[ node_ptr->dev_id - 1 ], positioning_ptr->rx_stamps[ node_ptr->rx_buf.dev_id - 1 ] );
        int64 pair_reply = stamp_minus( tx_stamp, pair_rx_stamp );
        int64 self_round = stamp_minus( rx_stamp, positioning_ptr->tx_stamps[ node_ptr->dev_id - 1 ] );

        positioning_ptr->ranges[ node_ptr->rx_buf.dev_id - 1 ] = 
        (( ( double )( self_round * pair_round - self_reply * pair_reply ) ) / ( self_round + pair_round + self_reply + pair_reply ) - ( ANALOG_DELAY_TICK << 1 )) / TICK_PER_US / 1e6 * C_SPEED;

        raw_pdoa_to_azi_elev( ( rf_channel == 1 ) ? pdoa_val : positioning_ptr->pdoa_vals[ node_ptr->rx_buf.dev_id - 1 ],
														( rf_channel == 1 ) ? positioning_ptr->pdoa_vals[ node_ptr->rx_buf.dev_id - 1 ] : pdoa_val,
														&positioning_ptr->azimuths[ node_ptr->rx_buf.dev_id - 1 ],
														&positioning_ptr->elevations[ node_ptr->rx_buf.dev_id - 1 ], uwb_config.pdoa1, uwb_config.pdoa2 );
        uwb_report_fillin_range( SELECT_MSG_TYPE, ( uint16 )( positioning_ptr->ranges[ node_ptr->rx_buf.dev_id - 1 ] * 100 ), node.dev_id, node.rx_buf.dev_id );
        uwb_report_fillin_pdoa( SELECT_MSG_TYPE, pdoa_val, rf_channel, node.dev_id, node.rx_buf.dev_id );
        uwb_report_fillin_pdoa( SELECT_MSG_TYPE, positioning_ptr->pdoa_vals[ node_ptr->rx_buf.dev_id - 1 ], 
        ( rf_channel == 1 ) ? 2 : 1, node.dev_id, node.rx_buf.dev_id );
    }
    else
    {
        positioning_ptr->ranges[ node_ptr->rx_buf.dev_id - 1 ] = 0;
        positioning_ptr->azimuths[ node_ptr->rx_buf.dev_id - 1 ] = 0;
				positioning_ptr->elevations[ node_ptr->rx_buf.dev_id - 1 ] = 0;
    }

    positioning_ptr->tx_stamps[ node_ptr->rx_buf.dev_id - 1 ] = tx_stamp;

    positioning_ptr->rx_stamps[ node_ptr->rx_buf.dev_id - 1 ] = rx_stamp;

    positioning_ptr->pdoa_vals[ node_ptr->rx_buf.dev_id - 1 ] = pdoa_val;

    positioning_ptr->frame_cnt[ node_ptr->rx_buf.dev_id - 1 ] = node_ptr->rx_buf.frame_info;

    return;
}

static void rand_rg_rx_ok_cb( const void* cb_data )
{
	if( node.state & RAND_RG_NODE_STATE_NEED_TX_MASK )
	{
			dwt_forcetrxoff();  // Shutdown the existing RX.
			dwt_writesysstatuslo( 0xffffffff );
			dwt_setgpiovalue(0xff);
			if( dwt_starttx( DWT_START_TX_DELAYED ) != DWT_SUCCESS ) 
			{
				int64 rx_stamp = 0;
				int32 sys_time = dwt_readsystimestamphi32();
				dwt_readrxtimestamp( ( uint8* )&rx_stamp );
				dwt_writesysstatuslo( 0xffffffff );
				dwt_setpreambledetecttimeout( ( 3 * RAND_RG_SPFRM_DUR_US ) >> 3 );
				dwt_setgpiovalue(0);
				dwt_rxenable(DWT_START_RX_IMMEDIATE);   // If TX failed, just start another RX.
				node.state &= RAND_RG_NODE_STATE_IN_CAPTURE_MASK;
				return;
			}
			else
			{
				node.state &= RAND_RG_NODE_STATE_IN_TX_MASK;
			}
	}
	
	if( !( node.state & RAND_RG_NODE_STATE_IN_CAPTURE_MASK ) )
	{
		mutexon();  // Prevent interrupted by timer event.
		if( !( node.state & RAND_RG_NODE_STATE_IN_TX_MASK ) )
		{
			dwt_rxenable( DWT_START_RX_IMMEDIATE );
		}
		mutexoff();

		uint16 rx_frame_len = dwt_getframelength() - 2;
		if( rx_frame_len == sizeof( RandRgFrame ) ) // Check if rx an aframe.
		{
			dwt_readrxdata( (uint8*)&node.rx_buf, rx_frame_len, 0 );

			if( node.rx_buf.dev_id == RAND_RG_SPECIFIC_DEVID )
			{
                if( node.dev_id != RAND_RG_SPECIFIC_DEVID )
                {
                    int64 rx_stamp = 0;
                    dwt_readrxtimestamp( ( uint8* )&rx_stamp );

                    dwt_writetxdata( 5, ( uint8* )&rx_stamp, ( uint8* )&node.tx_buf.frame_content[ 20 ] - ( uint8* )&node.tx_buf );

                    // TODO : RECORD STAMP & PDOA, AND CALC RANGE & AOA.
                    int16 pdoa_val = dwt_readpdoa();
                    update_positioning_statistics_upon_rx( &node, &positioning, rx_stamp, pdoa_val, rf_channel );
                }
                else if( node.dev_id == RAND_RG_SPECIFIC_DEVID )
                {
                    // Do nothing.
                }
            }
            else if( node.rx_buf.dev_id != RAND_RG_SPECIFIC_DEVID )
            {
                if( node.dev_id == RAND_RG_SPECIFIC_DEVID )
                {
                    int64 rx_stamp = 0;
                    dwt_readrxtimestamp( ( uint8* )&rx_stamp );

                    dwt_writetxdata( 5, ( uint8* )&rx_stamp, 
                    ( uint8* )&node.tx_buf.frame_content[ 5 * ( node.rx_buf.dev_id - node.dev_id ) ] - ( uint8* )&node.tx_buf );

                    // TODO : RECORD STAMP & PDOA, AND CALC RANGE & AOA.
                    int16 pdoa_val = dwt_readpdoa();
                    update_positioning_statistics_upon_rx( &node, &positioning, rx_stamp, pdoa_val, rf_channel );

                    update_syncing_statistics_upon_rx( &node, &syncing, rx_stamp, aframe_allocs );
                }
                else if( node.dev_id != RAND_RG_SPECIFIC_DEVID )
                {
                    int64 rx_stamp = 0;
                    dwt_readrxtimestamp( ( uint8* )&rx_stamp );

                    int16 pdoa_val = dwt_readpdoa();
                    update_positioning_statistics_upon_rx( &node, &positioning, rx_stamp, pdoa_val, rf_channel );

                    update_syncing_statistics_upon_rx( &node, &syncing, rx_stamp, aframe_allocs );
                }   
            }
		}
	}
	else
	{
		uint16 rx_frame_len = dwt_getframelength() - 2;
	
		int64 rx_stamp = 0;
		dwt_readrxtimestamp( (uint8*)&rx_stamp );
	
		dwt_readrxdata( (uint8*)&node.rx_buf, rx_frame_len, 0 );
	
		if( node.rx_buf.dev_id != node.dev_id )
		{
            node.curr_spfrm_stamp = stamp_add( rx_stamp, ( RAND_RG_SLOT_NUM - aframe_allocs[ node.rx_buf.dev_id - 1 ] + 1 ) * RAND_RG_FRAME_DUR_US * TICK_PER_US );
            memset( ( void* )&node.tx_buf, 0, sizeof( RandRgFrame ) );

            node.tx_buf.dev_id = node.dev_id;

            int64 tx_stamp = stamp_add( node.curr_spfrm_stamp, ( aframe_allocs[ node.dev_id - 1 ] - 1 ) * RAND_RG_FRAME_DUR_US * TICK_PER_US );
            tx_stamp >>= 9;
            tx_stamp <<= 9;
            memcpy( ( void* )&node.tx_buf.frame_content[ 0 ], ( void* )&tx_stamp, 5 );

            dwt_writetxdata( sizeof( RandRgFrame ), ( uint8* )&node.tx_buf, 0 );
            dwt_writetxfctrl( sizeof( RandRgFrame ) + 2, 0, 1 );
            dwt_setdelayedtrxtime( tx_stamp >> 8 );
            dwt_setgpiovalue( 0xff );
            if( dwt_starttx( DWT_START_TX_DELAYED ) != DWT_SUCCESS )
            {
                dwt_setgpiovalue(0);
                dwt_writesysstatuslo( 0xffffffff );
                dwt_rxenable( DWT_START_RX_IMMEDIATE );
            }
            else
            {
                node.state &= ~( RAND_RG_NODE_STATE_IN_CAPTURE_MASK );
                dwt_setpreambledetecttimeout(0);
            }
		}
		else
		{
			dwt_writesysstatuslo( 0xffffffff );
			dwt_rxenable( DWT_START_RX_IMMEDIATE );
		}
	}
}

static void rand_rg_timer_cb( nrf_timer_event_t event_type, void* p_context )
{
    switch( event_type )
    {
    case NRF_TIMER_EVENT_COMPARE0:
			
        if( dwt_readsysstatuslo() & DWT_INT_RXFCG_BIT_MASK )
        {
            node.state = RAND_RG_NODE_STATE_NEED_TX_MASK;
            break;
        }
        else
        {
            dwt_forcetrxoff();  // Shutdown the existing RX.
            dwt_writesysstatuslo( 0xffffffff );
            dwt_setgpiovalue( 0xff );
            if( dwt_starttx( DWT_START_TX_DELAYED ) != DWT_SUCCESS ) 
            {
                int32 sys_time = dwt_readsystimestamphi32();
                dwt_writesysstatuslo( 0xffffffff );
                dwt_setpreambledetecttimeout( ( 3 * RAND_RG_SPFRM_DUR_US ) >> 3 );
                dwt_setgpiovalue(0);
                dwt_rxenable(DWT_START_RX_IMMEDIATE);   // If TX failed, just start another RX.
                node.state = RAND_RG_NODE_STATE_IN_CAPTURE_MASK;
                break;
            }
            else
            {
                node.state = RAND_RG_NODE_STATE_IN_TX_MASK;
                break;
            }
        }
    case NRF_TIMER_EVENT_COMPARE1:
        break;
    default:
        break;
    }
}

static void rand_rg_tx_ok_cb( const void* cb_data )
{
		if( syncing.final_stamp_slide == 0 && node.dev_id == RAND_RG_SPECIFIC_DEVID ) unsync_count++;
		else unsync_count = 0;
	
		if( unsync_count < UNSYNC_TH )
		{
			node.state &= ~RAND_RG_NODE_STATE_IN_TX_MASK; // Mark the tx has been done.
		dwt_setgpiovalue(0);
			rf_channel = ( rf_channel == 1 ) ? 2 : 1;
			switch_rf_channel_to( rf_channel );
		dwt_rxenable( DWT_START_RX_IMMEDIATE );

			uint32 timer_count_us;
			timer_count_us = ( RAND_RG_SLOT_NUM ) * RAND_RG_FRAME_DUR_US - RAND_RG_TX_PRE_DUR_US;

			nrf_drv_timer_resume( nrf_timer_ptr );
			nrf_drv_timer_clear( nrf_timer_ptr );
			uint32 timer_count_tick = nrf_drv_timer_us_to_ticks( nrf_timer_ptr, timer_count_us );
			nrf_drv_timer_extended_compare( nrf_timer_ptr, NRF_TIMER_CC_CHANNEL0, timer_count_tick, NRF_TIMER_SHORT_COMPARE0_STOP_MASK, true );    // Timer intr only once.
			nrf_drv_timer_enable( nrf_timer_ptr );

			node.tx_buf.dev_id = node.dev_id;
			node.tx_buf.frame_info++;

			node.curr_spfrm_stamp = stamp_add( node.curr_spfrm_stamp, ( syncing.final_stamp_slide + RAND_RG_SPFRM_DUR_US * TICK_PER_US ) ); 

			int64 tx_stamp = stamp_add( node.curr_spfrm_stamp, ( aframe_allocs[ node.dev_id - 1 ] - 1 ) * RAND_RG_FRAME_DUR_US * TICK_PER_US );
			tx_stamp >>= 9;
			tx_stamp <<= 9;

			memcpy( ( void* )&node.tx_buf.frame_content[ 0 ], ( void* )&tx_stamp, 5 );

			dwt_writetxdata( sizeof( RandRgFrame ), ( uint8* )&node.tx_buf, 0 );
			dwt_setdelayedtrxtime( tx_stamp >> 8 );
			dwt_writetxfctrl( sizeof( RandRgFrame ) + 2, 0, 1 );

			tx_stamp = 0;
			dwt_readtxtimestamp( ( uint8* )&tx_stamp );
			update_positioning_statistics_upon_tx( &node, &positioning, tx_stamp );

			last_stamp_slide = syncing.final_stamp_slide;
			reset_syncing_statistics( &node, &syncing );
			
            uwb_report_fillin_self_devid( SELECT_MSG_TYPE, node.dev_id );
			uwb_report_mark_ready();
		}
		else
		{
			dwt_writesysstatuslo( 0xffffffff );
			dwt_setpreambledetecttimeout( ( 3 * RAND_RG_SPFRM_DUR_US ) >> 3 );
			dwt_setgpiovalue(0);
			dwt_rxenable(DWT_START_RX_IMMEDIATE);
			node.state = RAND_RG_NODE_STATE_IN_CAPTURE_MASK;
			unsync_count = 0;
		}
}

static void rand_rg_rx_err_cb( const void* cb_data )
{
    mutexon();  
    if( !( node.state & RAND_RG_NODE_STATE_IN_TX_MASK ) )
    {
        dwt_rxenable( DWT_START_RX_IMMEDIATE ); 
    }
    mutexoff();
}

static void rand_rg_rx_to_cb( const void* cb_data ) 
{
    if( node.dev_id != RAND_RG_SPECIFIC_DEVID )
    {
        node.curr_spfrm_stamp = stamp_add( ( ( ( int64 )dwt_readsystimestamphi32() ) << 8 ), RAND_RG_SPFRM_DUR_US * TICK_PER_US );
        
        memset( ( void* )&node.tx_buf, 0, sizeof( RandRgFrame ) );
        node.tx_buf.dev_id = node.dev_id;
        node.tx_buf.frame_info = 0;

        int64 tx_stamp = stamp_add( node.curr_spfrm_stamp, ( aframe_allocs[ node.dev_id - 1 ] - 1 ) * RAND_RG_FRAME_DUR_US * TICK_PER_US );
        tx_stamp >>= 9;
        tx_stamp <<= 9;

        memcpy( ( void* )&node.tx_buf.frame_content[ 0 ], ( void* )&tx_stamp, 5 );

        dwt_writetxdata( sizeof( RandRgFrame ), ( uint8* )&node.tx_buf, 0 );	
        dwt_writetxfctrl( sizeof( RandRgFrame ) + 2, 0, 1 );	
        dwt_setdelayedtrxtime( tx_stamp >> 8 );
        dwt_setgpiovalue( 0xff );
        if( dwt_starttx( DWT_START_TX_DELAYED ) == DWT_SUCCESS )
        {
            dwt_setpreambledetecttimeout( 0 );
            node.state &= ~RAND_RG_NODE_STATE_IN_CAPTURE_MASK;
            return;
        }
    }
	
RestartCapture:
	{
        dwt_setgpiovalue( 0 );
		dwt_writesysstatuslo( 0xffffffff );
		dwt_rxenable( DWT_START_RX_IMMEDIATE );
	}
}

void rand_rg_init_timer( nrf_drv_timer_t* timer_ptr ) 
{
    uint32 err_code;
    nrf_drv_timer_config_t timer_cfg = NRF_DRV_TIMER_DEFAULT_CONFIG;
	timer_cfg.interrupt_priority = 5;
    err_code = nrf_drv_timer_init( timer_ptr, &timer_cfg, rand_rg_timer_cb);
    APP_ERROR_CHECK(err_code);
    nrf_timer_ptr = timer_ptr;
}

// static void rand_rg_uart_cb( nrf_drv_uart_event_t * p_event, void* p_context )
// {
//     if( p_event->type == NRF_DRV_UART_EVT_RX_DONE ||
//         p_event->type == NRF_DRV_UART_EVT_ERROR )
//     {
//         nrf_drv_uart_rx( nrf_uart_ptr, uart_rx_buffer, 1 );
//         ring_buffer_push( &ring_buffer, uart_rx_buffer, 1 );
//     }
// }

// void rand_rg_init_uart( nrf_drv_uart_t* uart_ptr )
// {
//     nrf_drv_uart_config_t uart_cfg = NRF_DRV_UART_DEFAULT_CONFIG;
// 	uart_cfg.baudrate = NRF_UART_BAUDRATE_115200;
// 	uart_cfg.hwfc = NRF_UART_HWFC_DISABLED;
// 	uart_cfg.interrupt_priority = APP_IRQ_PRIORITY_LOWEST;
// 	uart_cfg.parity = NRF_UART_PARITY_EXCLUDED;
// 	uart_cfg.pselcts = CTS_PIN_NUMBER;
// 	uart_cfg.pselrts = RTS_PIN_NUMBER;
// 	uart_cfg.pselrxd = RX_PIN_NUMBER;
// 	uart_cfg.pseltxd = TX_PIN_NUMBER;
// 	nrf_drv_uart_init( uart_ptr, &uart_cfg, rand_rg_uart_cb );
//     nrf_uart_ptr = uart_ptr;
//     nrf_drv_uart_rx( nrf_uart_ptr, uart_rx_buffer, 1 );
// }

void rand_rg_start( rand_rg_dev_id_t dev_id )
{	
    node.dev_id = dev_id;
    node.curr_spfrm_stamp = 0;
    memset( ( void* )&node.rx_buf, 0, sizeof( node.rx_buf ) );
    memset( ( void* )&node.tx_buf, 0, sizeof( node.tx_buf ) );
    node.state = RAND_RG_NODE_STATE_IN_CAPTURE_MASK;

    reset_positioning_statistics( &node, &positioning );
    reset_syncing_statistics( &node, &syncing );

    uint32 err_code;

    /*dw3000 callback function setting*/   
    dwt_setcallbacks(&rand_rg_tx_ok_cb, &rand_rg_rx_ok_cb, &rand_rg_rx_to_cb, &rand_rg_rx_err_cb, NULL, NULL);
		
//		while( 1 )
//		{
//			spfrm_meas_rd_flag = 0;
//			
//		nrf_drv_timer_resume( &nrf_timer );
//		nrf_drv_timer_clear( &nrf_timer );
//			uint32 timer_count_tick = nrf_drv_timer_us_to_ticks( &nrf_timer, 6000 );
//				nrf_drv_timer_extended_compare( &nrf_timer, NRF_TIMER_CC_CHANNEL1, timer_count_tick, NRF_TIMER_SHORT_COMPARE1_STOP_MASK, true );
//        timer_count_tick = nrf_drv_timer_us_to_ticks( &nrf_timer, 3000 );
//        nrf_drv_timer_extended_compare( &nrf_timer, NRF_TIMER_CC_CHANNEL0, timer_count_tick, NRF_TIMER_SHORT_COMPARE1_STOP_MASK, true );
//				
//        nrf_drv_timer_enable( &nrf_timer );
//			
//			while( spfrm_meas_rd_flag == 0 )
//			{
//				;
//			}
//		}

	
	dwt_setpreambledetecttimeout( ( 3 * RAND_RG_SPFRM_DUR_US ) >> 3 );
	dwt_rxenable( DWT_START_RX_IMMEDIATE );
	
// 	double ranges[ RAND_RG_SLOT_NUM ];
// 	double azimuths[ RAND_RG_SLOT_NUM ];
//   double elevations[ RAND_RG_SLOT_NUM ];
	
// 	char asci_log_buffer[ 256 ];
// 	uint8 asci_log_length = 0;
	
// 	int16 binary_log_buffer[ 3 * RAND_RG_SLOT_NUM ];
	
// 	while( 1 )
// 	{
//         if( uart_tx_flag )
//         {
//             mutexon();
//             memcpy( ( void* )&ranges, ( void* )&positioning.ranges, sizeof( double ) * RAND_RG_SLOT_NUM );
//             memcpy( ( void* )&azimuths, ( void* )&positioning.azimuths, sizeof( double ) * RAND_RG_SLOT_NUM );
//             memcpy( ( void* )&elevations, ( void* )&positioning.elevations, sizeof( double ) * RAND_RG_SLOT_NUM );
// 						memset( ( void* )&positioning.ranges, 0, sizeof( double ) * RAND_RG_SLOT_NUM );
// 						memset( ( void* )&positioning.azimuths, 0, sizeof( double ) * RAND_RG_SLOT_NUM );
// 						memset( ( void* )&positioning.elevations, 0, sizeof( double ) * RAND_RG_SLOT_NUM );
//             uart_tx_flag = 0;
//             mutexoff();

// //						memset( ( void* )&binary_log_buffer, 0, sizeof( int16 ) * 3 * RAND_RG_SLOT_NUM );
// //						uint8 i;
// //						binary_log_buffer[ 0 ] = 0x0201;
// //						binary_log_buffer[ 1 ] = 0x0403;
// //						binary_log_buffer[ 2 ] = 0x0605;
// //						for( i = 0; i < RAND_RG_SLOT_NUM; i++ )
// //						{
// //								if( ranges[ i ] != 0 || azimuths[ i ] != 0 || elevations[ i ] != 0 )
// //								{
// //									binary_log_buffer[ 3 * ( ( i + 1 ) < node.dev_id ? ( i + 1 ) : ( i ) ) ] = ( int16 )( ranges[ i ] * 100 );
// //									binary_log_buffer[ 3 * ( ( i + 1 ) < node.dev_id ? ( i + 1 ) : ( i ) ) + 1 ] = ( int16 )azimuths[ i ];
// //									binary_log_buffer[ 3 * ( ( i + 1 ) < node.dev_id ? ( i + 1 ) : ( i ) ) + 2 ] = ( int16 )elevations[ i ];
// //								}
// //						}
// //						nrf_drv_uart_tx( nrf_uart_ptr, ( uint8* )&binary_log_buffer, sizeof( int16 ) * 3 * RAND_RG_SLOT_NUM );
// //            nrf_drv_uart_tx( &nrf_uart, ( uint8* )&ranges, sizeof( double ) * RAND_RG_SLOT_NUM );
// 						asci_log_length = 0;
// 						uint8 i;
// 						for( i = 0; i < RAND_RG_SLOT_NUM; i++ )
// 						{
// 								if( ranges[ i ] != 0 || azimuths[ i ] != 0 || elevations[ i ] != 0 ) 
// 									asci_log_length += sprintf( &asci_log_buffer[ asci_log_length ], "%d, %f, %f, %f\n", 
// 									i + 1, ranges[ i ], azimuths[ i ], elevations[ i ] );
// 						}
// 						nrf_drv_uart_tx( nrf_uart_ptr, ( uint8* )&asci_log_buffer, asci_log_length * sizeof( char ) );
//         }
// //		while( dist_meas_queue.head != dist_meas_queue.tail )
// //		{
// //			printf( "DevID = %u, Dist = %u.\r\n", dist_meas_queue.dist_meass[ dist_meas_queue.head ].dev_id, 
// //			dist_meas_queue.dist_meass[ dist_meas_queue.head ].dist );
// //			dist_meas_queue.head = ( ( dist_meas_queue.head + 1 ) >= dist_meas_queue.depth ) ? ( dist_meas_queue.head + 1 - dist_meas_queue.depth ) : ( dist_meas_queue.head + 1 );
// //		}
// //		while( pdoa_meas_queue.head != pdoa_meas_queue.tail )
// //		{
// //			printf( "DevID = %u, Pdoa = %d.\r\n", pdoa_meas_queue.pdoa_meass[ pdoa_meas_queue.head ].dev_id,
// //			pdoa_meas_queue.pdoa_meass[ pdoa_meas_queue.head ].pdoa );
// //			pdoa_meas_queue.head = ( ( pdoa_meas_queue.head + 1 ) >= pdoa_meas_queue.depth ) ? ( pdoa_meas_queue.head + 1 - pdoa_meas_queue.depth ) : ( pdoa_meas_queue.head + 1 );
// //		}
// // 		if( spfrm_meas_rd_flag == 1 )
// // 		{
// // 			mutexon();
// // 			memcpy( (void*)&local_report_pack, (void*)&report_pack, sizeof( ReportPack ) );
// // 			memset( (void*)&report_pack, 0, sizeof( ReportPack ) );
// // 			spfrm_meas_rd_flag = 0;
// // 			mutexoff();
			
// // 			uint8 i;
// // 			for( i = 0; i < RAND_RGRSP_SLOT_NUM; i++ ) 
// // 			{
// // 				local_report_pack.pair_meass[ i ].aoa = pdoa_to_aoa( local_report_pack.pair_meass[ i ].pdoa1, local_report_pack.pair_meass[ i ].pdoa2 );
// // 				if( local_report_pack.pair_meass[ i ].dist != 0 && local_report_pack.pair_meass[ i ].aoa != 0 )
// // 				{
// // 					local_report_pack.pair_meass[ i ].dev_id = ( ( i + 1 ) < node.dev_id ) ? ( i + 1 ) : ( i + 2 );
// // 				}
// // 			}

// // 			local_report_pack.frame_num = report_count++;
			
// // 			local_report_pack.dev_id = node.dev_id;
// // 			memcpy( ( void* )&local_report_pack.frame_head, ( void* )&report_pack_frame_head, 4 * sizeof( uint8 ) );
// // 			memcpy( ( void* )&local_report_pack.frame_end, ( void* )&report_pack_frame_end, 4 * sizeof( uint8 ) );
			
// // 			local_report_pack.check = cascaded_xor( (uint8*)&local_report_pack, ( uint8 )( (uint8*)&local_report_pack.check - (uint8*)&local_report_pack ) + 1 );
			
// // 			// log_length = 0;
// // 			// log_length += sprintf( ( char* )&log_buffer[ log_length ], "SERIAL ASCI\r\n" );
// // 			// for( i = 0; i < RAND_RGRSP_SLOT_NUM - 1; i++ )
// // 			// {
// // 			// 	if( local_report_pack.pair_meass[ i ].dist != 0 ) 
// // 			// 		log_length += sprintf( ( char* )&log_buffer[ log_length ], "DEV_ID = %u, Dist = %u.\r\n", 
// // 			// 			( i < ( node.dev_id - 1 ) ) ? i + 1 :	i + 2, local_report_pack.pair_meass[ i ].dist );
// // 			// 	if( local_report_pack.pair_meass[ i ].aoa != 0 ) 
// // 			// 		log_length += sprintf( ( char* )&log_buffer[ log_length ], "DEV_ID = %u, Aoa = %d.\r\n", 
// // 			// 		( i < ( node.dev_id - 1 ) ) ? i + 1 :	i + 2, local_report_pack.pair_meass[ i ].aoa );
// // 			// }
// // 			#ifdef USE_BLE
// // //			put_ring_log( log_buffer, log_length );
// // 			put_ring_log( ( uint8* )&local_report_pack, sizeof( ReportPack ) );
// // 			send_ring_log();
// // 			tx_ble_handler();
// // 			#else
// // //			send_app_uart_data( ( uint8* )&local_report_pack, sizeof( ReportPack ) );
// // 			send_app_uart_data( log_buffer, log_length );
// // 			#endif
// 		}
}