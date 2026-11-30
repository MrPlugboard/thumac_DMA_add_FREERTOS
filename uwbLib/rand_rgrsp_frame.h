#ifndef _RAND_RGRSP_FRAME
#define _RAND_RGRSP_FRAME

#include "rand_rgrsp_type.h"

void set_aframe_tx_stamp( RandRgrspNodePtr node_ptr,
                        rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][2],
                        rand_rgrsp_full_stamp_t tx_stamp, 
                        uint8 set_raw_tx_stamp_flag );

void* set_aframe_rx_stamp( RandRgrspNodePtr node_ptr, 
                        rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][2],
                        rand_rgrsp_full_stamp_t rx_stamp );

// Called after recv one aframe, extract full aframe txStamp from the shortened one.
rand_rgrsp_full_stamp_t get_aframe_tx_stamp( RandRgrspNodePtr node_ptr, rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ] );

rand_rgrsp_full_stamp_t get_aframe_rx_stamp( RandRgrspNodePtr node_ptr,
                                          rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ],
                                          rand_rgrsp_dev_id_t target_dev_id,
                                          rand_rgrsp_frame_type_t target_frame_id );

void* rand_rgrsp_frame_set_aoa( RandRgrspNodePtr node_ptr, int16 aoa_val );
int16 rand_rgrsp_frame_get_first_valid_aoa( RandRgrspNodePtr node_ptr, rand_rgrsp_dev_id_t* dev_id_ptr, uint8 direction );

// Called upon recv Rframe, return the address where dist value is filled in - WM, 20231030.
void* rand_rgrsp_frame_set_dist( RandRgrspNodePtr node_ptr, int16 dist );

#endif