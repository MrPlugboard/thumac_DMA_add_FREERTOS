#ifndef __RAND_RGRSP_AOA_MEAS
#define __RAND_RGRSP_AOA_MEAS

#include "common.h"
#include "rand_rgrsp_type.h"

void rand_rgrsp_aoa_meas_init( RandRgrspNodePtr node_ptr );
void rand_rgrsp_aoa_meas_next_spfrm( RandRgrspNodePtr node_ptr );
void rand_rgrsp_update_pdoa( RandRgrspNodePtr node_ptr, uint8 pdoa_id, int16 raw_pdoa_val, int16 pdoa1_adj, int16 pdoa2_adj );
int16 rand_rgrsp_get_pdoa( RandRgrspNodePtr node_ptr, uint8 pdoa_id );
double rand_rgrsp_remap_azimuth( double raw_azimuth, void* calib_ptr );
double rand_rgrsp_get_azimuth( RandRgrspNodePtr node_ptr );
double rand_rgrsp_get_elevation( RandRgrspNodePtr node_ptr );
int8 rand_rgrsp_get_azi_ele( RandRgrspNodePtr node_ptr, double* azi_ptr, double* ele_ptr );
void rand_rgrsp_aoa_capture(uint8 peer_id, int16 pdoa1[RAND_RGRSP_PDOA_WIN_LEN],
                            int16 pdoa2[RAND_RGRSP_PDOA_WIN_LEN]);
int8 rand_rgrsp_aoa_from_samples(const int16 pdoa1[RAND_RGRSP_PDOA_WIN_LEN],
                                 const int16 pdoa2[RAND_RGRSP_PDOA_WIN_LEN],
                                 double *azi_ptr, double *ele_ptr);

#endif
