#include "common.h"
#include "rand_rgrsp_type.h"
#include "rand_rgrsp_frame_cnt.h"

#define RAND_RGRSP_FRAME_TYPE_BIT_LEN       3
#define RAND_RGRSP_FRAME_TYPE_MASK          0x07
#define RAND_RGRSP_FRAME_COUNT_BIT_LEN      5
#define RAND_RGRSP_FRAME_COUNT_MASK         0xf8

static rand_rgrsp_frame_cnt_t frame_cnt = 0;

void rand_rgrsp_reset_frame_cnt( RandRgrspNodePtr node_ptr )
{
    frame_cnt = 0;
    return;
}

void rand_rgrsp_update_frame_cnt( RandRgrspNodePtr node_ptr )
{
		frame_cnt = ( frame_cnt == ( RAND_RGRSP_FRAME_COUNT_MASK >> RAND_RGRSP_FRAME_TYPE_BIT_LEN ) ) ? 0 : ( frame_cnt + 1 );
    return;
}

rand_rgrsp_frame_cnt_t rand_rgrsp_get_frame_cnt( RandRgrspNodePtr node_ptr )
{
		return frame_cnt;
}

rand_rgrsp_frame_cnt_t rand_rgrsp_get_rx_frame_cnt( RandRgrspNodePtr node_ptr )
{
    if( !node_ptr ) return 0;
    if( node_ptr->rx_buf.dev_id == 0 ) return 0;
    return ( node_ptr->rx_buf.frame_type >> RAND_RGRSP_FRAME_TYPE_BIT_LEN );
}

rand_rgrsp_frame_type_t rand_rgrsp_get_rx_frame_type( RandRgrspNodePtr node_ptr )
{
    if( !node_ptr ) return 0;
    if( node_ptr->rx_buf.dev_id == 0 ) return 0;
    return node_ptr->rx_buf.frame_type & RAND_RGRSP_FRAME_TYPE_MASK;
}

void rand_rgrsp_set_tx_frame_type_cnt( RandRgrspNodePtr node_ptr, rand_rgrsp_frame_type_t frame_type )
{
    if( !node_ptr ) return;
    if( frame_type == RAND_RGRSP_AFRAME_ID_1 || frame_type == RAND_RGRSP_AFRAME_ID_2 )
    {
        node_ptr->aframe_tx_buf.frame_type = 0;
        node_ptr->aframe_tx_buf.frame_type |= frame_type;
        node_ptr->aframe_tx_buf.frame_type |= ( frame_cnt << RAND_RGRSP_FRAME_TYPE_BIT_LEN );
    }
    else if( frame_type == RAND_RGRSP_RFRAME_ID_1 )
    {
        node_ptr->rframe_tx_buf.frame_type = 0;
        node_ptr->rframe_tx_buf.frame_type |= frame_type;
        node_ptr->rframe_tx_buf.frame_type |= ( frame_cnt << RAND_RGRSP_FRAME_TYPE_BIT_LEN );
    }
    else if( frame_type == RAND_RGRSP_DFRAME_ID_1 )
    {
        node_ptr->dframe_tx_buf.frame_type = 0;
        node_ptr->dframe_tx_buf.frame_type |= frame_type;
        node_ptr->dframe_tx_buf.frame_type |= ( frame_cnt << RAND_RGRSP_FRAME_TYPE_BIT_LEN );
    }
    else return;
}

void rand_rgrsp_sync_rx_frame_cnt( RandRgrspNodePtr node_ptr )
{
    if( !node_ptr ) return;
    if( node_ptr->rx_buf.dev_id == 0 ) return;
    rand_rgrsp_frame_cnt_t pair_frame_cnt = ( node_ptr->rx_buf.frame_type >> RAND_RGRSP_FRAME_TYPE_BIT_LEN );
    frame_cnt = ( pair_frame_cnt > frame_cnt ) ? pair_frame_cnt : frame_cnt;
    return;
}

rand_rgrsp_frame_type_t rand_rgrsp_get_tx_frame_type( RandRgrspNodePtr node_ptr )
{
    if( !node_ptr ) return 0;
    if( ( node_ptr->aframe_tx_buf.frame_type & RAND_RGRSP_FRAME_TYPE_MASK ) ) return ( node_ptr->aframe_tx_buf.frame_type & RAND_RGRSP_FRAME_TYPE_MASK );
    else if( ( node_ptr->rframe_tx_buf.frame_type & RAND_RGRSP_FRAME_TYPE_MASK ) ) return ( node_ptr->rframe_tx_buf.frame_type & RAND_RGRSP_FRAME_TYPE_MASK );
    else if( ( node_ptr->dframe_tx_buf.frame_type & RAND_RGRSP_FRAME_TYPE_MASK ) ) return ( node_ptr->dframe_tx_buf.frame_type & RAND_RGRSP_FRAME_TYPE_MASK );
    else return 0;
}