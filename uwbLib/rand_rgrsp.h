#ifndef _RAND_RGRSP
#define _RAND_RGRSP

#include "rand_rgrsp_type.h"
#include "nrf_drv_timer.h"
#include "nrf_drv_uart.h"
#include "thuwb_platform.h"

void rand_rgrsp_init_timer( nrf_drv_timer_t* timer_ptr );
void rand_rgrsp_init_uart( nrf_drv_uart_t* uart_ptr );
void rand_rgrsp_start( rand_rgrsp_dev_id_t dev_id );
void rand_rgrsp_timer_cb( void* handler_ptr, thuwb_platform_timer_event_t event_type, void* p_context );

#endif