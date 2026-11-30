#ifndef _RAND_RG
#define _RAND_RG

#include "nrf_drv_timer.h"
#include "nrf_drv_uart.h"

#include "rand_rg_type.h"

void rand_rg_init_uart( nrf_drv_uart_t* uart_ptr );
void rand_rg_init_timer( nrf_drv_timer_t* timer_ptr );
void rand_rg_start( rand_rg_dev_id_t dev_id );

#endif