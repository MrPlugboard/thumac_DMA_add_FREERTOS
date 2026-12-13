#ifndef TDMA_MAC_FIRMWARE_H
#define TDMA_MAC_FIRMWARE_H

#include <stdint.h>
#include "thuwb_platform.h"
#include "tdma_mac_core.h"

#define TDMA_MATRIX_FRAME_SIZE (20U + 8U * TDMA_MAC_NODES * (TDMA_MAC_NODES + 1U))

uint8_t tdma_mac_sync_device_id(void);
void tdma_mac_task(void *arg);
void tdma_calc_task(void *arg);
void tdma_mac_request_stop(void);
void tdma_mac_timer_cb(void *handler, thuwb_platform_timer_event_t event, void *context);

#endif
