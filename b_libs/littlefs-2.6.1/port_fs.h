
#ifndef __PORT_FS_H__
#define __PORT_FS_H__

#include <stdbool.h>
#include <stddef.h>

#include "common.h"
#include "lfs.h"
#include "nrf_flash.h"
#include "tiny_mm.h"


// extern uwb_config_t  uwb_config;
extern char resswitch;

extern void lfs_init(void);

void read_uwb_config(void);
void wirte_uwb_config(void);


#endif
