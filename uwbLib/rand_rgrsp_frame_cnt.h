#ifndef _RAND_RGRSP_FRAME_CNT
#define _RAND_RGRSP_FRAME_CNT

#include "common.h"
#include "rand_rgrsp_type.h"


void rand_rgrsp_reset_frame_cnt( RandRgrspNodePtr node_ptr );

void rand_rgrsp_update_frame_cnt( RandRgrspNodePtr node_ptr );

rand_rgrsp_frame_cnt_t rand_rgrsp_get_frame_cnt( RandRgrspNodePtr node_ptr );

rand_rgrsp_frame_cnt_t rand_rgrsp_get_rx_frame_cnt( RandRgrspNodePtr node_ptr );

rand_rgrsp_frame_type_t rand_rgrsp_get_rx_frame_type( RandRgrspNodePtr node_ptr );

void rand_rgrsp_set_tx_frame_type_cnt( RandRgrspNodePtr node_ptr, rand_rgrsp_frame_type_t frame_type );

void rand_rgrsp_sync_rx_frame_cnt( RandRgrspNodePtr node_ptr );

rand_rgrsp_frame_type_t rand_rgrsp_get_tx_frame_type( RandRgrspNodePtr node_ptr );

#endif