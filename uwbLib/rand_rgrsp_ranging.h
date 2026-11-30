#ifndef _RAND_RGRSP_RANGING
#define _RAND_RGRSP_RANGING

#include "rand_rgrsp_type.h"

void rand_rgrsp_ranging_init( RandRgrspNodePtr node_ptr );
void rand_rgrsp_ranging_renew( RandRgrspNodePtr node_ptr );
void rand_rgrsp_update_rx_aframe_stamp( RandRgrspNodePtr node_ptr, rand_rgrsp_full_stamp_t rx_stamp, rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ] );
void rand_rgrsp_update_tx_aframe_stamp( RandRgrspNodePtr node_ptr, rand_rgrsp_frame_type_t frame_type, rand_rgrsp_full_stamp_t tx_stamp );
double rand_rgrsp_update_clkDrift( rand_rgrsp_dev_id_t target_dev_id );
float rand_rgrsp_update_range_and_stamp_slide_ds( RandRgrspNodePtr node_ptr, rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ] );
float rand_rgrsp_update_range_and_stamp_slide_ss( RandRgrspNodePtr node_ptr, rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ] );
void rand_rgrsp_update_tdoa_forward_search( RandRgrspNodePtr node_ptr, rand_rgrsp_dev_id_t* target_dev_ids, float* tdoa_vals,
                                             rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ], uint8 search_count );
void rand_rgrsp_update_tdoa_backward_search( RandRgrspNodePtr node_ptr, rand_rgrsp_dev_id_t* target_dev_ids, float* tdoa_vals,
                                             rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ], uint8 search_count );    
rand_rgrsp_full_stamp_t rand_rgrsp_update_total_stamp_slide();                                

#endif