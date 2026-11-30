#ifndef _RAND_RGRSP_SYNC
#define _RAND_RGRSP_SYNC

#include "rand_rgrsp_type.h"

void rand_rgrsp_init_sync();
void rand_rgrsp_update_sync( RandRgrspNodePtr node_ptr, rand_rgrsp_slot_id_t aframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ][ 2 ],
                             rand_rgrsp_slot_id_t rframe_slot_allocs[ RAND_RGRSP_SLOT_NUM ], rand_rgrsp_full_stamp_t stamp );
rand_rgrsp_full_stamp_t rand_rgrsp_calc_sync();


#endif