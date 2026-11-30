#include "rand_rgrsp_sync.h"
#include "rand_rgrsp_frame_cnt.h"
#include "stdlib.h"
#include "string.h"

static StampSlidePerNode stamp_slide_per_node;

void rand_rgrsp_init_sync()
{
    memset( ( void* )&stamp_slide_per_node.stamp_slides, 0, RAND_RGRSP_SLOT_NUM * sizeof( int64 ) );
}

// Called after rx a frame, calc the relative slot time diff.
void rand_rgrsp_update_sync( RandRgrspNodePtr node_ptr, rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ],
                             rand_rgrsp_slot_id_t rframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ], rand_rgrsp_full_stamp_t stamp )
{
    if( !node_ptr ) return;
		rand_rgrsp_frame_type_t rx_frame_type = rand_rgrsp_get_rx_frame_type( node_ptr );
    if( rx_frame_type == RAND_RGRSP_AFRAME_ID_1 || rx_frame_type == RAND_RGRSP_AFRAME_ID_2 )
    {
        if( stamp_slide_per_node.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] == 0 )
        {
            rand_rgrsp_full_stamp_t pred_stamp = stamp_add( node_ptr->curr_spfrm_stamp,  
            ( aframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ][ FROM_FRAMETYPE_TO_INDEX( rx_frame_type ) ] - 1 ) * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US );
            stamp_slide_per_node.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 
            stamp_mod( stamp_minus( stamp, pred_stamp ), RAND_RGRSP_SPFRM_DUR_US * TICK_PER_US );
        }
    }
//    else if( node_ptr->rx_buf.frame_type == RAND_RGRSP_RFRAME_ID_1 )
//    {
//        if( stamp_slide_per_node.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] == 0 )
//        {
//            rand_rgrsp_full_stamp_t pred_stamp = node_ptr->curr_spfrm_stamp + 
//            ( rframe_slot_allocs[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] - 1 ) * RAND_RGRSP_RFRAME_SLOT_DUR_US * TICK_PER_US + 
//            RAND_RGRSP_AFRAME_NUM * RAND_RGRSP_AFRAME_SLOT_DUR_US * TICK_PER_US;
//            stamp_slide_per_node.stamp_slides[ FROM_DEVID_TO_INDEX( node_ptr->rx_buf.dev_id ) ] = 
//            stamp_minus( stamp, pred_stamp );
//        }
//    }
}

// Called after finish one round of spfrm, calc the overall slot stamp correction.
rand_rgrsp_full_stamp_t rand_rgrsp_calc_sync()
{
    uint8 i;
    uint8 cnt = 1;
    rand_rgrsp_full_stamp_t total_stamp_slide = 0;
    for( i = 0; i < RAND_RGRSP_SLOT_NUM; i++ )
    {
        if( stamp_slide_per_node.stamp_slides[ i ] != 0 )
        {
            total_stamp_slide += stamp_slide_per_node.stamp_slides[ i ];
            cnt++;
        }
    }

    // TODO : 64 bit divide.
    // bool negative_flag = ( total_stamp_slide < 0 );
    // total_stamp_slide = abs( total_stamp_slide );
    
    // int64 res = 0;
    // res += ( ( int32 )( total_stamp_slide & 0xffffffff ) ) / cnt;
    // res += ( ( int64 )( ( ( int32 )( total_stamp_slide >> 32 ) ) / cnt ) ) << 32;
    // res = negative_flag ? ( 0 - res ) : res;
    lldiv_t div_res = lldiv( total_stamp_slide, cnt );

    return div_res.quot;
}