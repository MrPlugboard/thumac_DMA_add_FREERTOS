#ifndef _WDT_H
#define _WDT_H
#include <stdint.h>
#include <stdbool.h>

#include "nrfx_wdt.h"

void wdt_init(void);
void feed_wdt_user(void);
void NotOSHardFault_Handler(uint32_t msp_addr);
__asm uint32_t getMSP(void);
#endif
