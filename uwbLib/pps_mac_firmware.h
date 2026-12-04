#ifndef PPS_MAC_FIRMWARE_H
#define PPS_MAC_FIRMWARE_H

#include <stdint.h>
#include "thuwb_platform.h"

#define PPS_OUTPUT_NONE 0
#define PPS_OUTPUT_LEGACY 1
#define PPS_OUTPUT_CSV 2
#ifndef PPS_OUTPUT_FORMAT
#define PPS_OUTPUT_FORMAT PPS_OUTPUT_LEGACY
#endif

void pps_mac_task(void *arg);
void pps_mac_timer_cb(void *handler, thuwb_platform_timer_event_t event, void *context);
int pps_mac_set_output_format(uint8_t format);
uint8_t pps_mac_get_output_format(void);

#endif
