#ifndef RAND_RGRSP_COMM_
#define RAND_RGRSP_COMM_

#include "common.h"
#include "rand_rgrsp_type.h"
void rand_rgrsp_comm_rtos_init(void);

#include "ringbuffer.h"

extern volatile ring_buf_t rand_rgrsp_comm_dout_ringbuffer;

#define RAND_RGRSP_COMM_BROADCAST_DEVID     0xff

// Slice and add several packages to list tail - WM, 20230911.
void rand_rgrsp_comm_put_package( rand_rgrsp_dev_id_t target_dev_id, 
                                  uint8 length,
                                  uint8* buf );                        

// Read one package from list head - WM, 20230911.
uint8 rand_rgrsp_comm_get_one_package( RandRgrspCommPackagePtr target_pkg_buf );

// Called when recv one aframe possibly containing commPkg - WM, 20230912.
void rand_rgrsp_comm_parse( RandRgrspNodePtr node_ptr );

// Called every superframe, increasing the lifetime of each non-null pkg buffer by one, and remove those have too large lifetime - WM, 20230913.
void rand_rgrsp_comm_remove_old_pkgbuf( RandRgrspNodePtr node_ptr );

#endif
