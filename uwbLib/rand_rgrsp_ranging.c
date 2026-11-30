#include "rand_rgrsp_ranging.h"
#include "rand_rgrsp_frame_cnt.h"
#include "rand_rgrsp_frame.h"
#include "rand_rgrsp_sync.h"

static RandRgrspRangingEg rand_rgrsp_ranging_engine;
static RandRgrspSyncEg rand_rgrsp_sync_engine;

extern uwb_config_t uwb_config;
#define ANALOG_DELAY_TICK ( uwb_config.rangeCoef )

void rand_rgrsp_ranging_init( RandRgrspNodePtr node_ptr )
{
    if( !node_ptr ) return;
    memset( ( void* )&rand_rgrsp_ranging_engine, 0, sizeof( RandRgrspRangingEg ) );
    memset( ( void* )&rand_rgrsp_sync_engine, 0, sizeof( RandRgrspSyncEg ) );
}

void rand_rgrsp_ranging_renew( RandRgrspNodePtr node_ptr )
{
    if( !node_ptr ) return;
    memset( ( void* )&rand_rgrsp_ranging_engine, 0, sizeof( RandRgrspRangingEg ) );
    memset( ( void* )&rand_rgrsp_sync_engine, 0, sizeof( RandRgrspSyncEg ) );   // TODO : clkDrift smoothing.
}

// Upon recv one aframe, recording its txStamp and rxStamp - WM, 20230912.
void rand_rgrsp_update_rx_aframe_stamp( RandRgrspNodePtr node_ptr, rand_rgrsp_full_stamp_t rx_stamp, 
                                        rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ] )
{
    if( !node_ptr ) return;
	
		rand_rgrsp_frame_type_t rx_frame_type = rand_rgrsp_get_rx_frame_type( node_ptr );
    if( rx_frame_type == RAND_RGRSP_AFRAME_ID_1 ||
        rx_frame_type == RAND_RGRSP_AFRAME_ID_2 )
    {
        // rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ FROM_FRAMETYPE_TO_INDEX( rx_frame_type ) ] = 
        // ( ( RandRgrspAFramePtr )&node_ptr->rx_buf )->tx_stamp;
        rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ FROM_FRAMETYPE_TO_INDEX( rx_frame_type ) ] = 
        get_aframe_tx_stamp( node_ptr, aframe_slot_allocs );
        rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ FROM_FRAMETYPE_TO_INDEX( rx_frame_type ) ] = 
        rx_stamp;
    }
}

// Upon trans one aframe, recording its txStamp - WM, 20230912.
void rand_rgrsp_update_tx_aframe_stamp( RandRgrspNodePtr node_ptr, rand_rgrsp_frame_type_t frame_type, rand_rgrsp_full_stamp_t tx_stamp )
{
    if( !node_ptr ) return;
    if( frame_type != RAND_RGRSP_AFRAME_ID_1 && frame_type != RAND_RGRSP_AFRAME_ID_2 ) return;

    rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ FROM_FRAMETYPE_TO_INDEX( frame_type ) ] = 
    tx_stamp;
}

static float normal_ds_twr_ranging( rand_rgrsp_full_stamp_t t1, rand_rgrsp_full_stamp_t r1, 
                                    rand_rgrsp_full_stamp_t t2, rand_rgrsp_full_stamp_t r2, 
                                    rand_rgrsp_full_stamp_t t3, rand_rgrsp_full_stamp_t r3 )
{
    if( t1 == 0 || r1 == 0 || t2 == 0 || r2 == 0 || t3 == 0 || r3 == 0 ) return 0;

	rand_rgrsp_full_stamp_t round1 = ( ( r2 - t1 ) < 0 ) ? ( TICK_MAX + r2 - t1 ) : ( r2 - t1 );
	rand_rgrsp_full_stamp_t reply1 = ( ( t2 - r1 ) < 0 ) ? ( TICK_MAX + t2 - r1 ) : ( t2 - r1 );
	rand_rgrsp_full_stamp_t round2 = ( ( r3 - t2 ) < 0 ) ? ( TICK_MAX + r3 - t2 ) : ( r3 - t2 );
	rand_rgrsp_full_stamp_t reply2 = ( ( t3 - r2 ) < 0 ) ? ( TICK_MAX + t3 - r2 ) : ( t3 - r2 );
	float dist = ( ((double)( round1 * round2 - reply1 * reply2 )) / ( round1 + round2 + reply1 + reply2 ) - ( ANALOG_DELAY_TICK << 1 ) ) / TICK_PER_MS / 1e3 * C_SPEED;
	return dist;
}

static float extend_ds_twr_ranging( rand_rgrsp_full_stamp_t t1, rand_rgrsp_full_stamp_t r1, 
                                    rand_rgrsp_full_stamp_t t2, rand_rgrsp_full_stamp_t r2, 
                                    rand_rgrsp_full_stamp_t t3, rand_rgrsp_full_stamp_t r3 )
{
    if( t1 == 0 || r1 == 0 || t2 == 0 || r2 == 0 || t3 == 0 || r3 == 0 ) return 0;

    rand_rgrsp_full_stamp_t interval1 = ( ( t3 - t2 ) < 0 ) ? ( TICK_MAX + t3 - t2 ) : ( t3 - t2 );
    rand_rgrsp_full_stamp_t interval2 = ( ( r3 - r2 ) < 0 ) ? ( TICK_MAX + r3 - r2 ) : ( r3 - r2 );
    rand_rgrsp_full_stamp_t reply = ( ( t2 - r1 ) < 0 ) ? ( TICK_MAX + t2 - r1 ) : ( t2 - r1 );
    rand_rgrsp_full_stamp_t round = ( ( r2 - t1 ) < 0 ) ? ( TICK_MAX + r2 - t1 ) : ( r2 - t1 );

    float cd = ( ( float )interval2 ) / interval1;
    float dist = ( ( round - reply * cd ) - ( ANALOG_DELAY_TICK << 2 ) ) / 2 / TICK_PER_MS / 1e3 * C_SPEED;

    return dist;
}

// Called whenever 2 aframes are received.
double rand_rgrsp_update_clkDrift( rand_rgrsp_dev_id_t target_dev_id )
{
    rand_rgrsp_full_stamp_t t1 = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 0 ];
    rand_rgrsp_full_stamp_t r1 = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 0 ];
    rand_rgrsp_full_stamp_t t2 = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 1 ];
    rand_rgrsp_full_stamp_t r2 = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 1 ];

    if( t1 == 0 || r1 == 0 || t2 == 0 || r2 == 0 ) return 0;
    
    rand_rgrsp_full_stamp_t round1 = ( ( t2 - t1 ) < 0 ) ? ( TICK_MAX + t2 - t1 ) : ( t2 - t1 );
    rand_rgrsp_full_stamp_t round2 = ( ( r2 - r1 ) < 0 ) ? ( TICK_MAX + r2 - r1 ) : ( r2 - r1 );

    double clkDrift = ((double)round2 ) / ( (double)round1 );   // Self / Pair - WM, 20231026.
    rand_rgrsp_ranging_engine.clk_drifts[ FROM_DEVID_TO_INDEX( target_dev_id ) ] = clkDrift;
    return clkDrift;   
}

float rand_rgrsp_update_range_and_stamp_slide_ss( RandRgrspNodePtr node_ptr, rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ] )
{
    if( !node_ptr ) 
    {
        rand_rgrsp_sync_engine.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
        rand_rgrsp_ranging_engine.ranges[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
        return 0;
    }

    if( rand_rgrsp_get_rx_frame_type( node_ptr ) != RAND_RGRSP_RFRAME_ID_1 )
    {
        rand_rgrsp_sync_engine.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
        rand_rgrsp_ranging_engine.ranges[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
        return 0;
    }

    double clkDrift = rand_rgrsp_ranging_engine.clk_drifts[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];  // Relative clock drift has been get upon recv 2nd aframe - WM, 20231026.
    // rand_rgrsp_update_clkDrift( node_ptr->rx_buf.dev_id );
    if( clkDrift == 0 ) 
    {
        rand_rgrsp_sync_engine.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
        rand_rgrsp_ranging_engine.ranges[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
        return 0;
    }
	
    double round, reply;

    rand_rgrsp_full_stamp_t self_t = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 0 ];
    rand_rgrsp_full_stamp_t pair_r = get_aframe_rx_stamp( node_ptr, aframe_slot_allocs, node_ptr->dev_id, RAND_RGRSP_AFRAME_ID_1 );
    rand_rgrsp_full_stamp_t pair_t = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ];
    rand_rgrsp_full_stamp_t self_r = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ];

    if( self_t == 0 || pair_r == 0 || pair_t == 0 || self_r == 0 )
    {
        rand_rgrsp_sync_engine.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
        rand_rgrsp_ranging_engine.ranges[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
        return 0;
    }

    float dist = 0;

    // Simultaneously get range and superframe difference - WM, 20231031.
    if( aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 0 ] < aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ] )
    {
        round = ( ( self_r - self_t ) < 0 ) ? ( TICK_MAX + self_r - self_t ) : ( self_r - self_t );
        reply = ( ( pair_t - pair_r ) < 0 ) ? ( TICK_MAX + pair_t - pair_r ) : ( pair_t - pair_r );

        dist = ( ( round - reply * clkDrift ) - ( ANALOG_DELAY_TICK * 4 ) ) / 2 / TICK_PER_MS / 1e3 * C_SPEED;

        int32_t pred = 
        ( (int32_t)aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ] - 
        (int32_t)aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 0 ] ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US;
        rand_rgrsp_full_stamp_t diff = 
        ( rand_rgrsp_full_stamp_t )( ( round + reply * clkDrift ) / 2 ) - pred;

        rand_rgrsp_sync_engine.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = diff;
    }
    else
    {
        round = ( ( pair_r - pair_t ) < 0 ) ? ( TICK_MAX + pair_r - pair_t ) : ( pair_r - pair_t );
        reply = ( ( self_t - self_r ) < 0 ) ? ( TICK_MAX + self_t - self_r ) : ( self_t - self_r );

        dist = ( ( round * clkDrift - reply ) - ( ANALOG_DELAY_TICK * 4 ) ) / 2 / TICK_PER_MS / 1e3 * C_SPEED;

        int32_t pred = 
        ( (int32_t)aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 0 ] - 
        (int32_t)aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ] ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US;
        rand_rgrsp_full_stamp_t diff = 
        pred - ( rand_rgrsp_full_stamp_t )( ( round * clkDrift + reply ) / 2 );
			
        rand_rgrsp_sync_engine.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = diff;
    }

    return ( dist > 0 ) ? dist : 0;
}

// Flag == 0 is the case where self initiate the ranging, Flag == 1 is the case where pair initiate the ranging - WM, 20231031.
#define rand_rgrsp_ds_twr( t1, r1, t2, r2, t3, r3, clkDrift, dist, diff, flag ) do                      \
{                                                                                                       \
    if( t1 == 0 || r1 == 0 || t2 == 0 || r2 == 0 || t3 == 0 || r3 == 0 )                                \
    {                                                                                                   \
        dist = 0;                                                                                       \
        diff = 0;                                                                                       \
        break;																							\
    }                                                                                                   \
                                                                                                        \
    rand_rgrsp_full_stamp_t round1 = ( ( r2 - t1 ) < 0 ) ? ( TICK_MAX + r2 - t1 ) : ( r2 - t1 );        \
    rand_rgrsp_full_stamp_t reply1 = ( ( t2 - r1 ) < 0 ) ? ( TICK_MAX + t2 - r1 ) : ( t2 - r1 );        \
    rand_rgrsp_full_stamp_t round2 = ( ( r3 - t2 ) < 0 ) ? ( TICK_MAX + r3 - t2 ) : ( r3 - t2 );        \
    rand_rgrsp_full_stamp_t reply2 = ( ( t3 - r2 ) < 0 ) ? ( TICK_MAX + t3 - r2 ) : ( t3 - r2 );        \
                                                                                                        \
    dist = ( ((float)( round1 * round2 - reply1 * reply2 )) / ((float)( round1 + round2 + reply1 + reply2 )) - ( ANALOG_DELAY_TICK << 1 ) ) / TICK_PER_MS / 1e3 * C_SPEED;  \
                                                                                                        \
    if( flag == 0 ) diff = ( round1 + reply1 * clkDrift - round2 * clkDrift - reply2 ) / 2;             \
    else diff = ( reply2 * clkDrift + round2 - round1 * clkDrift - reply1 ) / 2;                        \
} while ( 0 );                                                                                      


// Called after rx an rframe, calc the corresponding range via normal ds-twr or extended ds-twr according to slot distributions.
float rand_rgrsp_update_range_and_stamp_slide_ds( RandRgrspNodePtr node_ptr, rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ] )
{
    if( !node_ptr )
    {
        rand_rgrsp_sync_engine.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
        rand_rgrsp_ranging_engine.ranges[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
        return 0;
    }

    if( rand_rgrsp_get_rx_frame_type( node_ptr ) != RAND_RGRSP_RFRAME_ID_1 )
    {
        rand_rgrsp_sync_engine.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
        rand_rgrsp_ranging_engine.ranges[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
        return 0;
    }

    double clkDrift = rand_rgrsp_ranging_engine.clk_drifts[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
    if( clkDrift == 0 )
    {
        rand_rgrsp_sync_engine.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
        rand_rgrsp_ranging_engine.ranges[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
        return 0;
    }
    
    rand_rgrsp_full_stamp_t t1, r1, t2, r2, t3, r3;

    if( rand_rgrsp_get_rx_frame_type( node_ptr ) != RAND_RGRSP_RFRAME_ID_1 ) return 0;

    if( aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 0 ] < aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 1 ] &&
        aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 1 ] < aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 1 ] )
    {
        t1 = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 0 ];
        r1 = get_aframe_rx_stamp( node_ptr, aframe_slot_allocs, node_ptr->dev_id, RAND_RGRSP_AFRAME_ID_1 );
        t2 = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 1 ];
        r2 = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 1 ];
        t3 = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 1 ];
        r3 = get_aframe_rx_stamp( node_ptr, aframe_slot_allocs, node_ptr->dev_id, RAND_RGRSP_AFRAME_ID_2 );

        float dist, diff;
        int32_t predicted_diff;
        rand_rgrsp_ds_twr( t1, r1, t2, r2, t3, r3, clkDrift, dist, diff, 0 );
        
        // float dist = normal_ds_twr_ranging( t1, r1, t2, r2, t3, r3 );
        if( dist != 0 )
        {
            rand_rgrsp_ranging_engine.ranges[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = dist;
            predicted_diff = ( 2 * (int32_t)aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 1 ] - 
            (int32_t)aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 0 ] - 
            (int32_t)aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 1 ] ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US;
            rand_rgrsp_sync_engine.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] =
            diff - predicted_diff;
            rand_rgrsp_sync_engine.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] >>= 1;

            return dist;
        }
        else
        {
            rand_rgrsp_sync_engine.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
            rand_rgrsp_ranging_engine.ranges[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
            return 0;  
        }
    }
    else if( aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ] < aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 1 ] &&
             aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 1 ] < aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 1 ] )  
    {
        t1 = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ];
        r1 = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ];
        t2 = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 1 ];
        r2 = get_aframe_rx_stamp( node_ptr, aframe_slot_allocs, node_ptr->dev_id, RAND_RGRSP_AFRAME_ID_2 );
        t3 = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 1 ];
        r3 = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 1 ];

        float dist, diff;
        int32_t predicted_diff; // Sometime the final stamp slide becomes zero when there is no middle var - WM, 20231114.
        rand_rgrsp_ds_twr( t1, r1, t2, r2, t3, r3, clkDrift, dist, diff, 1 );

        // float dist = normal_ds_twr_ranging( t1, r1, t2, r2, t3, r3 );
        if( dist != 0 )
        {
            rand_rgrsp_ranging_engine.ranges[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = dist;
						
            predicted_diff = ( (int32_t)aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 1 ] +
            (int32_t)aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ] - 
            2 * (int32_t)aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 1 ] ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US;
            rand_rgrsp_sync_engine.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 
            diff - predicted_diff;
            rand_rgrsp_sync_engine.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] >>= 1;

            return dist;
        }
        else
        {
            rand_rgrsp_sync_engine.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
            rand_rgrsp_ranging_engine.ranges[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 0;
            return 0;              
        }
    }
    // else if( aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 1 ] < aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 0 ] )
    // {
    //     t1 = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 1 ];
    //     r1 = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 1 ];
    //     t2 = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 0 ];
    //     r2 = get_aframe_rx_stamp( node_ptr, aframe_slot_allocs, node_ptr->dev_id, RAND_RGRSP_AFRAME_ID_1 );
    //     t3 = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 1 ];
    //     r3 = get_aframe_rx_stamp( node_ptr, aframe_slot_allocs, node_ptr->dev_id, RAND_RGRSP_AFRAME_ID_2 );

    //     float dist = extend_ds_twr_ranging( t1, r1, t2, r2, t3, r3 );
    //     rand_rgrsp_ranging_engine.ranges[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = dist;
    //     return dist;
    // }
    // else if( aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 1 ] < aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ] )
    // {
    //     t1 = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 1 ];
    //     r1 = get_aframe_rx_stamp( node_ptr, aframe_slot_allocs, node_ptr->dev_id, RAND_RGRSP_AFRAME_ID_1 );
    //     t2 = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ];
    //     r2 = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ];
    //     t3 = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 1 ];
    //     r3 = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 1 ];

    //     float dist = extend_ds_twr_ranging( t1, r1, t2, r2, t3, r3 );
    //     rand_rgrsp_ranging_engine.ranges[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = dist;
    //     return dist;
    // }
    else 
    {
        rand_rgrsp_ranging_engine.ranges[ node_ptr->rx_buf.dev_id ] = 0;
        rand_rgrsp_sync_engine.stamp_slides[ node_ptr->rx_buf.dev_id ] = 0;
        return 0;
    }
}

rand_rgrsp_full_stamp_t rand_rgrsp_update_total_stamp_slide()
{
    uint8_t i;
    uint8_t cnt = 1;
    rand_rgrsp_full_stamp_t total_stamp_slide = 0;
    for( i = 0; i < RAND_RGRSP_SLOT_NUM; i++ )
    {
        if( rand_rgrsp_sync_engine.stamp_slides[ i ] != 0 )
        {
            total_stamp_slide += rand_rgrsp_sync_engine.stamp_slides[ i ];
            cnt++;
        }
    }

    lldiv_t div_res = lldiv( total_stamp_slide, cnt );
    return div_res.quot;
}

static float tdoa_ranging( rand_rgrsp_full_stamp_t r1, rand_rgrsp_full_stamp_t r2,
                  rand_rgrsp_full_stamp_t t, rand_rgrsp_full_stamp_t r,
                  double clkDrift )
{
    if( r1 == 0 || r2 == 0 || t == 0 || r == 0 ) return 0;
    if( clkDrift == 0 ) return 0;

    double reply = stamp_minus( t, r1 );
    double round = stamp_minus( r, r2 );

    float tdoa = ( round - ( reply + ( ANALOG_DELAY_TICK << 1 ) ) * clkDrift ) / TICK_PER_MS * 1e-3 * C_SPEED;
    return tdoa;
}

void rand_rgrsp_update_tdoa_forward_search( RandRgrspNodePtr node_ptr, rand_rgrsp_dev_id_t* target_dev_ids, float* tdoa_vals,
                                             rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ], uint8_t search_count )  
{
    if( !node_ptr ) 
    {
        // Zero devID indicates invalid tdoa value - WM, 20231026.
        memset( ( void* )target_dev_ids, 0, search_count * sizeof( rand_rgrsp_dev_id_t ) );
        return;
    }
    double clk_drift = rand_rgrsp_ranging_engine.clk_drifts[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
    // ( rand_rgrsp_ranging_engine.clk_drifts[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] == 0 ) ? 
    // rand_rgrsp_update_clkDrift( node_ptr->rx_buf.dev_id ) : rand_rgrsp_ranging_engine.clk_drifts[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
    if( clk_drift == 0 )
    {
        // Zero devID indicates invalid tdoa value - WM, 20231026.
        memset( ( void* )target_dev_ids, 0, search_count * sizeof( rand_rgrsp_dev_id_t ) );
        return;
    }

		// Zero devID indicates invalid tdoa value - WM, 20231026.
		memset( ( void* )target_dev_ids, 0, search_count * sizeof( rand_rgrsp_dev_id_t ) );
    rand_rgrsp_full_stamp_t pair_t = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ];
    rand_rgrsp_full_stamp_t self_r = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ];
    uint8_t searched_count = 0;
    rand_rgrsp_dev_id_t target_dev_id = ( node_ptr->rx_buf.dev_id == RAND_RGRSP_SLOT_NUM ) ? 1 : ( node_ptr->rx_buf.dev_id + 1 );
    while( target_dev_id != node_ptr->rx_buf.dev_id )
    {
        if( target_dev_id != node_ptr->dev_id )
        {
            if( rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 0 ] != 0 &&
                node_ptr->rx_buf.rx_stamps[ 0 ][ ( target_dev_id < node_ptr->rx_buf.dev_id ) ? FROM_DEVID_TO_INDEX( target_dev_id ) : 
                ( FROM_DEVID_TO_INDEX( target_dev_id ) - 1 ) ] != 0 )   // Both pair and self recv - WM, 20231026.
            {
                rand_rgrsp_full_stamp_t pair_r_target = get_aframe_rx_stamp( node_ptr, aframe_slot_allocs, target_dev_id, RAND_RGRSP_AFRAME_ID_1 );
                rand_rgrsp_full_stamp_t self_r_target = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 0 ];
                target_dev_ids[ searched_count ] = target_dev_id;
                tdoa_vals[ searched_count ] = tdoa_ranging( pair_r_target, self_r_target, pair_t, self_r, clk_drift );
                if( (searched_count++) == search_count ) break;
            }
        }
        target_dev_id = ( target_dev_id == RAND_RGRSP_SLOT_NUM ) ? 1 : ( target_dev_id + 1 );
    }

    return;
}

void rand_rgrsp_update_tdoa_backward_search( RandRgrspNodePtr node_ptr, rand_rgrsp_dev_id_t* target_dev_ids, float* tdoa_vals,
                                             rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ], uint8_t search_count )  
{
    if( !node_ptr ) 
    {
        // Zero devID indicates invalid tdoa value - WM, 20231026.
        memset( ( void* )target_dev_ids, 0, search_count * sizeof( rand_rgrsp_dev_id_t ) );
        return;
    }
    double clk_drift = rand_rgrsp_ranging_engine.clk_drifts[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
    // ( rand_rgrsp_ranging_engine.clk_drifts[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] == 0 ) ? 
    // rand_rgrsp_update_clkDrift( node_ptr->rx_buf.dev_id ) : rand_rgrsp_ranging_engine.clk_drifts[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
    if( clk_drift == 0 )
    {
        // Zero devID indicates invalid tdoa value - WM, 20231026.
        memset( ( void* )target_dev_ids, 0, search_count * sizeof( rand_rgrsp_dev_id_t ) );
        return;
    }

		// Zero devID indicates invalid tdoa value - WM, 20231026.
		memset( ( void* )target_dev_ids, 0, search_count * sizeof( rand_rgrsp_dev_id_t ) );
    rand_rgrsp_full_stamp_t pair_t = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ];
    rand_rgrsp_full_stamp_t self_r = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ];
    uint8_t searched_count = 0;
    rand_rgrsp_dev_id_t target_dev_id = ( node_ptr->rx_buf.dev_id == 1 ) ? RAND_RGRSP_SLOT_NUM : ( node_ptr->rx_buf.dev_id - 1 );
    while( target_dev_id != node_ptr->rx_buf.dev_id )
    {
        if( target_dev_id != node_ptr->dev_id )
        {
            if( rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 0 ] != 0 &&
                node_ptr->rx_buf.rx_stamps[ 0 ][ ( target_dev_id < node_ptr->rx_buf.dev_id ) ? FROM_DEVID_TO_INDEX( target_dev_id ) : 
                ( FROM_DEVID_TO_INDEX( target_dev_id ) - 1 ) ] != 0 )   // Both pair and self recv - WM, 20231026.
            {
                rand_rgrsp_full_stamp_t pair_r_target = get_aframe_rx_stamp( node_ptr, aframe_slot_allocs, target_dev_id, RAND_RGRSP_AFRAME_ID_1 );
                rand_rgrsp_full_stamp_t self_r_target = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 0 ];
                target_dev_ids[ searched_count ] = target_dev_id;
                tdoa_vals[ searched_count ] = tdoa_ranging( pair_r_target, self_r_target, pair_t, self_r, clk_drift );
                if( (searched_count++) == search_count ) break;
            }
        }
        target_dev_id = ( target_dev_id == 1 ) ? RAND_RGRSP_SLOT_NUM : ( target_dev_id - 1 );
    }

    return;
}

// float rand_rgrsp_update_tdoa_backward_search( RandRgrspNodePtr node_ptr, rand_rgrsp_dev_id_t* target_dev_id_ptr,
//                               rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ] )
// {
//     if( !node_ptr ) return 0;
//     double clk_drift = ( rand_rgrsp_ranging_engine.clk_drifts[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] == 0 ) ? 
//     rand_rgrsp_update_clkDrift( node_ptr->rx_buf.dev_id ) : rand_rgrsp_ranging_engine.clk_drifts[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];
//     if( clk_drift == 0 )
//     {
//         *target_dev_id_ptr = 0;
//         return 0;
//     }

//     rand_rgrsp_dev_id_t target_dev_id = ( node_ptr->rx_buf.dev_id == 1 ) ? RAND_RGRSP_SLOT_NUM : ( node_ptr->rx_buf.dev_id - 1 );
//     while( target_dev_id != node_ptr->rx_buf.dev_id )
//     {
//         if( target_dev_id != node_ptr->dev_id )
//         {
//             if( rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 0 ] != 0 &&
//                 node_ptr->rx_buf.rx_stamps[ 0 ][ ( target_dev_id < node_ptr->rx_buf.dev_id ) ? FROM_DEVID_TO_INDEX( target_dev_id ) : 
//                 ( FROM_DEVID_TO_INDEX( target_dev_id ) - 1 ) ] != 0 ) break;
//         }
//         target_dev_id = ( target_dev_id == 1 ) ? RAND_RGRSP_SLOT_NUM : ( target_dev_id - 1 );
//     }

//     if( target_dev_id == node_ptr->rx_buf.dev_id )
//     {
//         *target_dev_id_ptr = 0;
//         return 0;
//     }

//     rand_rgrsp_full_stamp_t pair_r_target = get_aframe_rx_stamp( node_ptr, aframe_slot_allocs, target_dev_id, RAND_RGRSP_AFRAME_ID_1 );
//     rand_rgrsp_full_stamp_t self_r_target = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 0 ];
//     rand_rgrsp_full_stamp_t pair_t = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ];
//     rand_rgrsp_full_stamp_t self_r = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ];

//     *target_dev_id_ptr = target_dev_id;
//     return tdoa_ranging( pair_r_target, self_r_target, pair_t, self_r, clk_drift );
// }

float rand_rgrsp_update_tdoa( RandRgrspNodePtr node_ptr, rand_rgrsp_dev_id_t target_dev_id, 
                              rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ] )
{
    if( !node_ptr ) return 0;

    float clk_drift = rand_rgrsp_update_clkDrift( node_ptr->rx_buf.dev_id );
    if( clk_drift == 0 ) return 0;

    uint8_t rx_dev_id_slot_sel, target_dev_id_slot_sel;
    rand_rgrsp_slot_id_t min_slot_diff = RAND_RGRSP_AFRAME_NUM;
    uint8_t i, j;
    for( i = 0; i <= 1; i++ )
    {
        for( j = 0; j <= 1; j++ )
        {
            rand_rgrsp_slot_id_t abs_slot_diff = abs( aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ i ] - 
                aframe_slot_allocs[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ j ] );
            if( abs_slot_diff < min_slot_diff )
            {
                min_slot_diff = abs_slot_diff;
                rx_dev_id_slot_sel = i;
                target_dev_id_slot_sel = j;
            }
        }
    }

    rand_rgrsp_full_stamp_t pair_r_target = get_aframe_rx_stamp( node_ptr, aframe_slot_allocs, target_dev_id, 
    j == 0 ? RAND_RGRSP_AFRAME_ID_1 : RAND_RGRSP_AFRAME_ID_2 );
    rand_rgrsp_full_stamp_t self_r_target = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ j ];
    rand_rgrsp_full_stamp_t pair_t = rand_rgrsp_ranging_engine.tx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ i ];
    rand_rgrsp_full_stamp_t self_r = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ i ];

    return tdoa_ranging( pair_r_target, self_r_target, pair_t, self_r, clk_drift );

    // if( abs( aframe_slot_allocs[ FROM_DEVID_TO_INDEX( target_dev_id ) ][0] -  ) )

    // rand_rgrsp_full_stamp_t pair_r1_target = get_aframe_rx_stamp( node_ptr, aframe_slot_id_allocs, target_dev_id, RAND_RGRSP_AFRAME_ID_1 );
    // rand_rgrsp_full_stamp_t pair_r2_target = get_aframe_rx_stamp( node_ptr, aframe_slot_id_allocs, target_dev_id, RAND_RGRSP_AFRAME_ID_2 );
    // rand_rgrsp_full_stamp_t self_r1_target = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 0 ];
    // rand_rgrsp_full_stamp_t self_r2_target = rand_rgrsp_ranging_engine.rx_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 1 ];

    // rand_rgrsp_full_stamp_t pair_reply = 0;

    // if( self_r1_target != 0 && self_r2_target != 0 )
    // {
    //     bool aframe_sel_flag = ( llabs( stamp_minus( self_r2, self_r1_target ) ) < llabs( stamp_minus( self_r2, self_r2_target ) ) );
    //     rand_rgrsp_full_stamp_t pair_r_target = ( aframe_sel_flag ) ?
    //     get_aframe_rx_stamp( node_ptr, aframe_slot_id_allocs, target_dev_id, RAND_RGRSP_AFRAME_ID_1 ) : 
    //     get_aframe_rx_stamp( node_ptr, aframe_slot_id_allocs, target_dev_id, RAND_RGRSP_AFRAME_ID_2 );
    //     rand_rgrsp_full_stamp_t pair_reply = stamp_minus( pair_t2, pair_r_target );
    //     rand_rgrsp_full_stamp_t self_round = stamp_minus( self_r2, ( aframe_sel_flag ) ? self_r1_target : self_r2_target );
    // }

    // if( node_ptr->tx_buf.aframe_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 1 ] != 0 &&
    //     node_ptr->rx_buf.aframe_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 1 ] != 0 )
    // {
    //     pair_reply = stamp_minus( pair_t2, node_ptr->rx_buf.aframe_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 1 ] );
    //     self_round = stamp_minus( self_r2, tx_buf_valid_flag ? node_ptr->tx_buf.aframe_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 1 ] : 
    //     node_ptr->prev_tx.aframe_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 1 ] );
    // }

    // if( node_ptr->tx_buf.aframe_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 0 ] != 0 &&
    //     node_ptr->rx_buf.aframe_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 0 ] != 0 )
    // {
    //     int64_t pair_reply2 = stamp_minus( pair_t2, node_ptr->rx_buf.aframe_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 0 ] );
    //     if( pair_reply == 0 || abs( pair_reply2 ) < abs( pair_reply ) )
    //     {
    //         pair_reply = stamp_minus( pair_t2, node_ptr->rx_buf.aframe_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 0 ] );
    //         self_round = stamp_minus( self_r2, tx_buf_valid_flag ? node_ptr->tx_buf.aframe_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 0 ] : 
    //         node_ptr->prev_tx.aframe_stamps[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ 0 ] );
    //     }
    // }

    // if( pair_reply == 0 || self_round == 0 ) return 0;
    // else
    // {
    //     return ( self_round - pair_reply * clk_drift ) / TICK_PER_MS / 1e3 * C_SPEED;   // TODO : antenna delay.
    // }
}