#include "rand_rgrsp_frame.h"
#include "rand_rgrsp_frame_cnt.h"
#include "stdlib.h"

// Called after tx, prepare the next tx frame's tx stamp, fill into txbuf.
void set_aframe_tx_stamp( RandRgrspNodePtr node_ptr,
                        rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][2],
                        rand_rgrsp_full_stamp_t tx_stamp,
                        uint8 set_raw_tx_stamp_flag )
{
    if( !node_ptr ) return;

    rand_rgrsp_frame_type_t curr_aframe_type = rand_rgrsp_get_tx_frame_type( node_ptr );    // Frame type should be previously setted into txbuf - WM, 20230912.
    if( curr_aframe_type == RAND_RGRSP_AFRAME_ID_1 )
    {
        node_ptr->aframe_tx_buf.tx_stamp = ( stamp_minus( tx_stamp, node_ptr->curr_spfrm_stamp ) -  
        ( aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 0 ] - 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US ); 
    }
    else if( curr_aframe_type == RAND_RGRSP_AFRAME_ID_2 )
    {
        node_ptr->aframe_tx_buf.tx_stamp = ( stamp_minus( tx_stamp, node_ptr->curr_spfrm_stamp ) -  
        ( aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ][ 1 ] - 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US );
    }

    if( set_raw_tx_stamp_flag != 0 )
        node_ptr->aframe_tx_buf.aframe_flex_content.raw_tx_stamp = tx_stamp;
    return;
}

// Called after rx an aframe, calc the shortened stamp and fill into txbuf.
void* set_aframe_rx_stamp( RandRgrspNodePtr node_ptr, 
                        rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][2],
                        rand_rgrsp_full_stamp_t rx_stamp )
{
    if( !node_ptr ) return NULL;
		
		rand_rgrsp_frame_type_t rx_frame_type = rand_rgrsp_get_rx_frame_type( node_ptr );
    if( rx_frame_type != RAND_RGRSP_AFRAME_ID_1 && rx_frame_type != RAND_RGRSP_AFRAME_ID_2 ) return NULL;

    rand_rgrsp_full_stamp_t full_stamp_diff = rx_stamp - node_ptr->curr_spfrm_stamp;
    if( full_stamp_diff < 0 ) full_stamp_diff += TICK_MAX;

    rand_rgrsp_short_stamp_t short_stamp_diff = ( full_stamp_diff - 
    ( aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ FROM_FRAMETYPE_TO_INDEX( rx_frame_type ) ] - 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US ) >> 2;

    rand_rgrsp_short_stamp_t* stamp_ptr = 
    &node_ptr->rframe_tx_buf.rx_stamps[ FROM_FRAMETYPE_TO_INDEX( rx_frame_type ) ]
    [ ( node_ptr->dev_id < node_ptr->rx_buf.dev_id ) ? ( FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) - 1 ) : 
    FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ];

    *stamp_ptr = short_stamp_diff;

    return stamp_ptr;
}

// Called after recv one aframe, extract full aframe txStamp from the shortened one - WM, 20230912.
rand_rgrsp_full_stamp_t get_aframe_tx_stamp( RandRgrspNodePtr node_ptr, rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ] )
{
    if( !node_ptr ) return 0;
    rand_rgrsp_frame_type_t curr_rxframe_type = rand_rgrsp_get_rx_frame_type( node_ptr );

    if( curr_rxframe_type == RAND_RGRSP_AFRAME_ID_1 )
        return ( rand_rgrsp_full_stamp_t )( ( ( RandRgrspAFramePtr )&node_ptr->rx_buf )->tx_stamp ) + 
                ( rand_rgrsp_full_stamp_t )( ( aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 0 ] - 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US );
    else if( curr_rxframe_type == RAND_RGRSP_AFRAME_ID_2 )
        return ( rand_rgrsp_full_stamp_t )( ( ( RandRgrspAFramePtr )&node_ptr->rx_buf )->tx_stamp ) + 
                ( rand_rgrsp_full_stamp_t )( ( aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ 1 ] - 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US );
    else return 0;
}

// Called after rx an rframe and before ranging, calc the full stamp from the rxbuf.
rand_rgrsp_full_stamp_t get_aframe_rx_stamp( RandRgrspNodePtr node_ptr,
                                          rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ],
                                          rand_rgrsp_dev_id_t target_dev_id,
                                          rand_rgrsp_frame_type_t target_frame_id )
{
    if( !node_ptr ) return 0;

    rand_rgrsp_short_stamp_t short_stamp_diff;
    rand_rgrsp_full_stamp_t full_stamp;

    short_stamp_diff = node_ptr->rx_buf.rx_stamps[ FROM_FRAMETYPE_TO_INDEX( target_frame_id ) ]
    [ ( node_ptr->rx_buf.dev_id < target_dev_id ) ? ( FROM_DEVID_TO_INDEX( target_dev_id ) - 1 ) : 
    FROM_DEVID_TO_INDEX( target_dev_id ) ];
    full_stamp = ( ( ( rand_rgrsp_full_stamp_t )short_stamp_diff ) << 2 ) + 
    ( aframe_slot_allocs[ FROM_DEVID_TO_INDEX( target_dev_id ) ][ FROM_FRAMETYPE_TO_INDEX( target_frame_id ) ] - 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US;

    return ( short_stamp_diff == 0 ) ? 0 : full_stamp;
}

void* rand_rgrsp_frame_set_aoa( RandRgrspNodePtr node_ptr, int16 aoa_val )
{
    if( !node_ptr ) return 0;

    rand_rgrsp_dev_id_t self_dev_id = node_ptr->dev_id;
    rand_rgrsp_dev_id_t pair_dev_id = node_ptr->rx_buf.dev_id;

    int16* ptr = &node_ptr->rframe_tx_buf.rx_stamps[ 1 ][ ( pair_dev_id > self_dev_id ) ? ( FROM_DEVID_TO_INDEX( pair_dev_id ) - 1 ) : FROM_DEVID_TO_INDEX( pair_dev_id ) ];
    *ptr = ( aoa_val | 0x8000 );

    return ptr;
}

// Called upon recv Rframe, return the address where dist value is filled in - WM, 20231030.
void* rand_rgrsp_frame_set_dist( RandRgrspNodePtr node_ptr, int16 dist )
{
    if( !node_ptr ) return 0;
    rand_rgrsp_dev_id_t self_dev_id = node_ptr->dev_id;
    rand_rgrsp_dev_id_t pair_dev_id = node_ptr->rx_buf.dev_id;
    int16* ptr = &node_ptr->dframe_tx_buf.dists[ ( pair_dev_id > self_dev_id ) ? ( FROM_DEVID_TO_INDEX( pair_dev_id ) - 1 ) : FROM_DEVID_TO_INDEX( pair_dev_id ) ];
    *ptr = dist;
    return ptr;
}

int16 rand_rgrsp_frame_get_first_valid_aoa( RandRgrspNodePtr node_ptr, rand_rgrsp_dev_id_t* dev_id_ptr, uint8 direction )
{
    if( !node_ptr || !dev_id_ptr ) return 0;

    rand_rgrsp_dev_id_t rx_dev_id = node_ptr->rx_buf.dev_id;
    int16 aoa_val = 0;
    if( direction == 1 )
    {
        rand_rgrsp_dev_id_t prev_dev_id = ( rx_dev_id == 1 ) ? DEV_NUM : ( rx_dev_id - 1 );
        while( prev_dev_id != rx_dev_id )
        {
            if( prev_dev_id == node_ptr->dev_id )
						{
							prev_dev_id = ( prev_dev_id == 1 ) ? DEV_NUM : ( prev_dev_id - 1 );
							continue;
						}

            aoa_val = node_ptr->rx_buf.rx_stamps[ 1 ][ ( prev_dev_id > rx_dev_id ) ? ( FROM_DEVID_TO_INDEX( prev_dev_id ) - 1 ) : FROM_DEVID_TO_INDEX( prev_dev_id ) ];
            if( aoa_val & 0x8000 )
                break;

            prev_dev_id = ( prev_dev_id == 1 ) ? DEV_NUM : ( prev_dev_id - 1 );
        }

        if( prev_dev_id == rx_dev_id )
        {
            *dev_id_ptr = 0;
            return 0;
        }
        else
        {
            *dev_id_ptr = prev_dev_id;
					return ( aoa_val & 0x4000 ) ? ( aoa_val ) : ( aoa_val & 0x7fff );
        }
    }
    else if( direction == 2 )
    {
        rand_rgrsp_dev_id_t prev_dev_id = ( rx_dev_id == DEV_NUM ) ? 1 : ( rx_dev_id + 1 );
        while( prev_dev_id != rx_dev_id )
        {
            if( prev_dev_id == node_ptr->dev_id )
						{
							prev_dev_id = ( prev_dev_id == DEV_NUM ) ? 1 : ( prev_dev_id + 1 );
							continue;
						}

            aoa_val = node_ptr->rx_buf.rx_stamps[ 1 ][ ( prev_dev_id > rx_dev_id ) ? ( FROM_DEVID_TO_INDEX( prev_dev_id ) - 1 ) : FROM_DEVID_TO_INDEX( prev_dev_id ) ];
            if( aoa_val & 0x8000 )
                break;

            prev_dev_id = ( prev_dev_id == DEV_NUM ) ? 1 : ( prev_dev_id + 1 );
        }

        if( prev_dev_id == rx_dev_id )
        {
            *dev_id_ptr = 0;
            return 0;
        }
        else
        {
            *dev_id_ptr = prev_dev_id;
            return ( aoa_val & 0x4000 ) ? ( aoa_val ) : ( aoa_val & 0x7fff );
        }
    }
    else if( direction == 3 )
    {
        aoa_val = node_ptr->rx_buf.rx_stamps[ 1 ][ ( node_ptr->dev_id > rx_dev_id ) ? ( FROM_DEVID_TO_INDEX( node_ptr->dev_id ) - 1 ) : FROM_DEVID_TO_INDEX( node_ptr->dev_id ) ];
        if( aoa_val & 0x8000 )
        {
            *dev_id_ptr = node_ptr->dev_id;
            return ( aoa_val & 0x4000 ) ? ( aoa_val ) : ( aoa_val & 0x7fff );
        }
        else
        {
            *dev_id_ptr = 0;
            return 0;
        }
    }
}