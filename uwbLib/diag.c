#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>

#include "nrf_drv_uart.h"
#include "nrf_delay.h"

#include "deca_device_api.h"
#include "deca_vals.h"

#include "common.h"

void uart_block_tx( uint8* addr, uint16 len );
char print_buf[ 512 ];

static void rx_ok_cb( const void* cb_data )
{
    dwt_rxdiag_t diagnostics;
    dwt_readdiagnostics( &diagnostics );

    memset( ( void* )&print_buf, 0, 512 );
    uint32 len = sprintf( print_buf, "ciaDiag = %u, ipatovPeak = %u, ipatovPower = %u, ipatovF1 = %u, ipatovF2 = %u, ipatovF3 = %u, ipatovFpIndex = %u\r\n", 
    diagnostics.ciaDiag1, diagnostics.ipatovPeak, diagnostics.ipatovPower, diagnostics.ipatovF1, diagnostics.ipatovF2, diagnostics.ipatovF3, diagnostics.ipatovFpIndex );
    uart_block_tx( ( uint8* )&print_buf, len );
	
		nrf_delay_us( 1000000 );

    dwt_rxenable( DWT_START_RX_IMMEDIATE );
}

static void rx_to_cb( const void* cb_data )
{
    dwt_rxenable( DWT_START_RX_IMMEDIATE );
}

static void rx_err_cb( const void* cb_data )
{
    dwt_rxenable( DWT_START_RX_IMMEDIATE );
}

void diag_start( uint8 dev_id ) 
{
    dwt_configciadiag( DW_CIA_DIAG_LOG_ALL );

    dwt_setcallbacks( NULL, &rx_ok_cb, &rx_to_cb, &rx_err_cb, NULL, NULL );

    dwt_rxenable( DWT_START_RX_IMMEDIATE );
}