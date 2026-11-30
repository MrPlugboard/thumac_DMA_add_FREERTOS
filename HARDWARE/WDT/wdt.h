#ifndef _WDT_H
#define _WDT_H
#include <stdint.h>
#include <stdbool.h>

#include "sys.h"
#include "nrf_drv_rtc.h"
#include "nrfx_wdt.h"
#include "nrf_drv_clock.h"
void wdt_init(void);
void feed_wdt_user(void);
void NotOSHardFault_Handler(u32 msp_addr);
__asm u32 getMSP(void);
#endif
