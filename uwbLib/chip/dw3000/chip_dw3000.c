#include <stdint.h>
#include <string.h>

#include <deca_spi.h>
#include <deca_device_api.h>
#include <deca_interface.h>
#include <deca_vals.h>
#include <deca_regs.h>

#include "../platform/thuwb_platform.h"
#include "../thuwb_chip.h"

static thuwb_chip_serial_write_t serial_write = NULL;
static thuwb_chip_serial_read_t serial_read = NULL;
static thuwb_chip_serial_write_with_crc_t serial_write_with_crc = NULL;
static thuwb_chip_parallel_write_t parallel_write = NULL;
static thuwb_chip_parallel_read_t parallel_read = NULL;
static thuwb_chip_sleep_us_t sleep_us = NULL;

static inline int dw3000_serial_write( uint32_t header_len, uint8_t* header_buf, uint32_t body_len, uint8_t* body_buf )
{
    if( serial_write )
    {
        serial_write( header_len, header_buf, body_len, body_buf );
    }
    return 0;
}

static inline int dw3000_serial_write_with_crc( uint32_t header_len, uint8_t* header_buf, uint32_t body_len, uint8_t* body_buf, uint8_t crc )
{
    if( serial_write_with_crc )
    {
        serial_write_with_crc( header_len, header_buf, body_len, body_buf, crc );
    }
    return 0;
}

static inline int dw3000_serial_read( uint32_t header_len, uint8_t* header_buf, uint32_t read_len, uint8_t* read_buf )
{
    if( serial_read )
    {
        serial_read( header_len, header_buf, read_len, read_buf );
    }
    return 0;
}

// DW3000 API.
extern struct dwchip_s* dw;
extern struct dwchip_s _dw;
extern struct dwt_spi_s _spi;

static dwt_config_t dw3000_config;

static void dw3000_transform_config( thuwb_chip_config_t* from, dwt_config_t* to )
{
    switch ( from->channel_sel )
    {
    case THUWB_CHIP_CHANNEL_SEL_5:
        to->chan = 5;
        break;
    case THUWB_CHIP_CHANNEL_SEL_9:
        to->chan = 9;
        break;
    default:
        to->chan = 5;
        break;
    }

    switch ( from->preamble_len )
    {
    case THUWB_CHIP_PREAMBLE_LEN_128:
        to->txPreambLength = DWT_PLEN_128;
        break;
    case THUWB_CHIP_PREAMBLE_LEN_256:
        to->txPreambLength = DWT_PLEN_256;
        break;
    case THUWB_CHIP_PREAMBLE_LEN_512:
        to->txPreambLength = DWT_PLEN_512;
        break;
    default:
        to->txPreambLength = DWT_PLEN_128;
        break;
    }

    to->rxPAC = DWT_PAC8;   // TODO : SELECT BY OTHER PARAMS - WM, 20231106.

    to->txCode = 9;
    to->rxCode = 9;

    to->sfdType = 1;

    switch ( from->bit_rate )
    {
    case THUWB_CHIP_BITRATE_850K:
        to->dataRate = DWT_BR_850K;
        break;
    case THUWB_CHIP_BITRATE_6M8:
        to->dataRate = DWT_BR_6M8;
        break;
    default:
        to->dataRate = DWT_BR_850K;
        break;
    }

    switch ( from->phr_mode )
    {
    case THUWB_CHIP_PHRMODE_STD:
        to->phrMode = DWT_PHRMODE_STD;
        break;
    case THUWB_CHIP_PHRMODE_EXT:
        to->phrMode = DWT_PHRMODE_EXT;
        break;
    default:
        to->phrMode = DWT_PHRMODE_STD;
        break;
    }

    to->phrRate = DWT_PHRRATE_STD;

    to->sfdTO = 0;

    if( from->sts_mode != THUWB_CHIP_STS_MODE_OFF )
    {
        to->stsMode = DWT_STS_MODE_1 | DWT_STS_MODE_SDC;
        to->stsLength = DWT_STS_LEN_128;
    }

    to->pdoaMode = DWT_PDOA_M3;
}

// DW3000 has one tx channel and one rx channel - WM, 20231114.
static thuwb_chip_tx_channel_t tx_channel;
static thuwb_chip_rx_channel_t rx_channel;
#define CHIP_DW3000_TX_CHANNEL_OCCUPY_MASK          0x01
#define CHIP_DW3000_RX_CHANNEL_OCCUPY_MASK          0x02
static uint8_t chip_dw3000_channel_occupy_flag = 0; // Bits indicating the occupy state of each channel - WM, 20231114.

static thuwb_chip_tx_channel_t* dw3000_get_available_tx_channel( void )
{
    if( chip_dw3000_channel_occupy_flag & CHIP_DW3000_TX_CHANNEL_OCCUPY_MASK ) return NULL;
    else return &tx_channel;
}

static thuwb_chip_rx_channel_t* dw3000_get_available_rx_channel( void )
{
    if( chip_dw3000_channel_occupy_flag & CHIP_DW3000_RX_CHANNEL_OCCUPY_MASK ) return NULL;
    else return &rx_channel;
}

static void dw3000_return_tx_channel( thuwb_chip_tx_channel_t* p_channel )
{
    if( ( p_channel == ( &tx_channel ) ) && ( chip_dw3000_channel_occupy_flag & CHIP_DW3000_TX_CHANNEL_OCCUPY_MASK ) )
        chip_dw3000_channel_occupy_flag &= ( ~CHIP_DW3000_TX_CHANNEL_OCCUPY_MASK );
    return;
}

static void dw3000_return_rx_channel( thuwb_chip_rx_channel_t* p_channel )
{
    if( ( p_channel == ( &rx_channel ) ) && ( chip_dw3000_channel_occupy_flag & CHIP_DW3000_RX_CHANNEL_OCCUPY_MASK ) )
        chip_dw3000_channel_occupy_flag &= ( ~CHIP_DW3000_RX_CHANNEL_OCCUPY_MASK );
    return;
}

static thuwb_chip_ret_code_t dw3000_get_systime( int64_t* buf )
{
    if( buf )
    {
        *buf = ( ( int64_t )dwt_readsystimestamphi32() ) << 8;
        return THUWB_CHIP_SUCCESS;
    }
    return THUWB_CHIP_ARG_ERR;
}

// RX channel functions.
static thuwb_chip_ret_code_t dw3000_turn_on_rx( thuwb_chip_rx_channel_t* p )
{
    if( rx_channel.state & THUWB_CHIP_RX_CHANNEL_UNAVAILABLE ) return THUWB_CHIP_EXEC_ERR;  // This indicating tx is already turn on - WM, 20231114. 
    dwt_setgpiovalue( 0x00 );   // Gain - WM, 20231114.
    rx_channel.state &= 0xf0;
    rx_channel.state |= THUWB_CHIP_RX_CHANNEL_OPEN;
    tx_channel.state |= THUWB_CHIP_TX_CHANNEL_UNAVAILABLE;
    return THUWB_CHIP_SUCCESS;
}

static thuwb_chip_ret_code_t dw3000_set_delayed_trxtime( uint32_t t )
{
    dwt_setdelayedtrxtime( t );
    return THUWB_CHIP_SUCCESS;
}

static thuwb_chip_ret_code_t dw3000_set_delayed_rx_time( thuwb_chip_rx_channel_t* p, uint32_t t )
{
    dwt_setdelayedtrxtime( t );
    return THUWB_CHIP_SUCCESS;
}

static thuwb_chip_ret_code_t dw3000_set_preamble_timeout( thuwb_chip_rx_channel_t* p, uint32_t t )
{
    dwt_setpreambledetecttimeout( t );
    return THUWB_CHIP_SUCCESS;
}

static thuwb_chip_ret_code_t dw3000_start_rx( thuwb_chip_rx_channel_t* p, thuwb_chip_start_rx_mode_t mode )
{
    if( ( rx_channel.state & 0x0f ) != THUWB_CHIP_RX_CHANNEL_OPEN ) return THUWB_CHIP_EXEC_ERR; // Start should be after turn on - WM, 20231114.
    if( mode == THUWB_CHIP_START_RX_IMMEDIATE ) 
    {
        if( dwt_rxenable( DWT_START_RX_IMMEDIATE ) == DWT_SUCCESS )
        {
            rx_channel.state &= 0xf0;
            rx_channel.state |= THUWB_CHIP_RX_CHANNEL_RUNNING;
            return THUWB_CHIP_SUCCESS;
        }
        else
        {
            // At this time channel state should be still open - WM, 20231114.
            return THUWB_CHIP_EXEC_ERR;
        }
    }
    else if( mode == THUWB_CHIP_START_RX_DELAYED ) 
    {
        if( dwt_rxenable( DWT_START_RX_DELAYED ) == DWT_SUCCESS )
        {
            rx_channel.state &= 0xf0;
            rx_channel.state |= THUWB_CHIP_RX_CHANNEL_RUNNING;
            return THUWB_CHIP_SUCCESS;
        }
        else
        {
            return THUWB_CHIP_EXEC_ERR;
        }
    }
    else return THUWB_CHIP_ARG_ERR;
}

static thuwb_chip_ret_code_t dw3000_stop_rx( thuwb_chip_rx_channel_t* p )
{
    dwt_forcetrxoff();
    rx_channel.state &= 0xf0;
    rx_channel.state |= THUWB_CHIP_RX_CHANNEL_FINISH;
    return THUWB_CHIP_SUCCESS;
}

static thuwb_chip_ret_code_t dw3000_get_rx_len( thuwb_chip_rx_channel_t* p, uint32_t* buf )
{
    if( !buf ) return THUWB_CHIP_ARG_ERR;
    uint16_t len = dwt_getframelength();
    *buf = len - 2; // 2 for crc - WM, 20231114.
    return THUWB_CHIP_SUCCESS;
}

static thuwb_chip_ret_code_t dw3000_get_rx_stamp( thuwb_chip_rx_channel_t* p, int64_t* stamp_p )
{
    if( !stamp_p ) return THUWB_CHIP_ARG_ERR;
    dwt_readrxtimestamp( ( uint8_t* )stamp_p );
    return THUWB_CHIP_SUCCESS;
}

static thuwb_chip_ret_code_t dw3000_get_rx_data( thuwb_chip_rx_channel_t* p, uint8_t* buf, uint32_t len, uint32_t offset )
{
    if( !buf || len == 0 ) return THUWB_CHIP_ARG_ERR;
    dwt_readrxdata( buf, len, offset );
    return THUWB_CHIP_SUCCESS;
}

static thuwb_chip_ret_code_t dw3000_get_pdoa( thuwb_chip_rx_channel_t* p, int32_t* buf )
{
    if( !buf ) return THUWB_CHIP_ARG_ERR;
    int16_t pdoa_val = dwt_readpdoa();
    *buf = pdoa_val;
    return THUWB_CHIP_SUCCESS;
}

static thuwb_chip_ret_code_t dw3000_turn_off_rx( thuwb_chip_rx_channel_t* p )
{
    dwt_writesysstatuslo( 0xffffffff );
    rx_channel.state &= 0xf0;
    rx_channel.state |= THUWB_CHIP_RX_CHANNEL_CLOSE;
    tx_channel.state &= ( ~THUWB_CHIP_TX_CHANNEL_UNAVAILABLE ); // From now on tx channel can be turned on - WM, 20231114.
    return THUWB_CHIP_SUCCESS;
}

// TX channel functions.
static thuwb_chip_ret_code_t dw3000_turn_on_tx( thuwb_chip_tx_channel_t* p )
{
    if( tx_channel.state & THUWB_CHIP_TX_CHANNEL_UNAVAILABLE ) return THUWB_CHIP_EXEC_ERR;  // This indicates rx channel have already been turned on - WM, 20231114.
    dwt_setgpiovalue( 0xff );   // Gain - WM, 20231114.
    tx_channel.state &= 0xf0;
    tx_channel.state |= THUWB_CHIP_TX_CHANNEL_OPEN;
    rx_channel.state |= THUWB_CHIP_RX_CHANNEL_UNAVAILABLE;
    return THUWB_CHIP_SUCCESS;
}

static thuwb_chip_ret_code_t dw3000_set_delayed_tx_time( thuwb_chip_tx_channel_t* p, uint32_t t )
{
    dwt_setdelayedtrxtime( t );
    return THUWB_CHIP_SUCCESS;
}

static thuwb_chip_ret_code_t dw3000_set_tx_data( thuwb_chip_tx_channel_t* p, uint8_t* buf, uint32_t len, uint32_t offset )
{
    if( !buf || len == 0 ) return THUWB_CHIP_ARG_ERR;
    return dwt_writetxdata(len, buf, offset) == DWT_SUCCESS ?
        THUWB_CHIP_SUCCESS : THUWB_CHIP_EXEC_ERR;
}

static thuwb_chip_ret_code_t dw3000_set_tx_len( thuwb_chip_tx_channel_t* p, uint32_t len )
{
    dwt_writetxfctrl( len + 2, 0, 1 );
    return THUWB_CHIP_SUCCESS;
}

static thuwb_chip_ret_code_t dw3000_start_tx_with_diag(void *p, thuwb_chip_start_tx_mode_t mode,
                                                    thuwb_chip_tx_start_diag_t *diag)
{
    int result;
    (void)p;
    if ((tx_channel.state & 0x0f) != THUWB_CHIP_TX_CHANNEL_OPEN)
        return THUWB_CHIP_EXEC_ERR;
    if (mode == THUWB_CHIP_START_TX_IMMEDIATE) {
        result = dwt_starttx(DWT_START_TX_IMMEDIATE);
    } else if (mode != THUWB_CHIP_START_TX_DELAYED) {
        return THUWB_CHIP_ARG_ERR;
    } else if (diag == NULL) {
        result = dwt_starttx(DWT_START_TX_DELAYED);
    } else {
        dwt_tx_start_status_t status = {0};
        result = dwt_starttx_with_status(DWT_START_TX_DELAYED, &status);
        diag->command_stamp = (uint64_t)status.command_time_hi << 8U;
        diag->command_issued = status.command_issued;
        diag->sys_status = status.sys_status;
        diag->sys_state = status.sys_state;
        diag->hpdwarn = (status.sys_status & SYS_STATUS_HPDWARN_BIT_MASK) != 0;
        diag->txerr = status.sys_state == DW_SYS_STATE_TXERR;
    }
    if (result != DWT_SUCCESS) return THUWB_CHIP_EXEC_ERR;
    tx_channel.state &= 0xf0;
    tx_channel.state |= THUWB_CHIP_TX_CHANNEL_RUNNING;
    return THUWB_CHIP_SUCCESS;
}

static thuwb_chip_ret_code_t dw3000_start_tx(void *p, thuwb_chip_start_tx_mode_t mode)
{
    return dw3000_start_tx_with_diag(p, mode, NULL);
}

static thuwb_chip_ret_code_t dw3000_get_tx_stamp( thuwb_chip_tx_channel_t* p, int64_t* stamp_p )
{
    if( !stamp_p ) return THUWB_CHIP_ARG_ERR;
    dwt_readtxtimestamp( ( uint8_t* )stamp_p );
    return THUWB_CHIP_SUCCESS;
}

static thuwb_chip_ret_code_t dw3000_turn_off_tx( thuwb_chip_tx_channel_t* p )
{
    // Clear status is also done in dwt_isr - WM, 20231114.
    dwt_writesysstatuslo( 0xffffffff );
    dwt_setgpiovalue( 0x00 );
    tx_channel.state &= 0xf0;
    tx_channel.state |= THUWB_CHIP_TX_CHANNEL_CLOSE;
    rx_channel.state &= ( ~THUWB_CHIP_RX_CHANNEL_UNAVAILABLE );
    return THUWB_CHIP_SUCCESS;
}

// Event proc.
static thuwb_chip_event_callback_t tx_ok_cb = NULL;
static thuwb_chip_event_callback_t rx_ok_cb = NULL;
static thuwb_chip_event_callback_t rx_to_cb = NULL;
static thuwb_chip_event_callback_t rx_err_cb = NULL;

static void dw3000_tx_ok_cb_wrapper( const dwt_cb_data_t* p )
{
    tx_channel.state &= 0xf0;
    tx_channel.state |= THUWB_CHIP_TX_CHANNEL_FINISH;
    tx_channel.resflag = THUWB_CHIP_TX_CHANNEL_SUCCESS;
    if( tx_ok_cb ) tx_ok_cb( NULL );
    return;
}

static void dw3000_rx_ok_cb_wrapper( const dwt_cb_data_t* p )
{
    rx_channel.state &= 0xf0;
    rx_channel.state |= THUWB_CHIP_RX_CHANNEL_FINISH;
    rx_channel.resflag = THUWB_CHIP_RX_CHANNEL_SUCCESS;
    if( rx_ok_cb ) rx_ok_cb( NULL );
    return;
}

static void dw3000_rx_to_cb_wrapper( const dwt_cb_data_t* p )
{
    rx_channel.state &= 0xf0;
    rx_channel.state |= THUWB_CHIP_RX_CHANNEL_FINISH;
    rx_channel.resflag = THUWB_CHIP_RX_CHANNEL_TIMEOUT;
    if( rx_to_cb ) rx_to_cb( NULL );
    return;
}

static void dw3000_rx_err_cb_wrapper( const dwt_cb_data_t* p )
{
    rx_channel.state &= 0xf0;
    rx_channel.state |= THUWB_CHIP_RX_CHANNEL_FINISH;
    rx_channel.resflag = THUWB_CHIP_RX_CHANNEL_DEC_ERR;
    if( rx_err_cb ) rx_err_cb( NULL );
    return;
}

static void dw3000_set_tx_ok_cb( thuwb_chip_event_callback_t cb )
{
    tx_ok_cb = cb;
}

static void dw3000_set_rx_ok_cb( thuwb_chip_event_callback_t cb )
{
    rx_ok_cb = cb;
}

static void dw3000_set_rx_to_cb( thuwb_chip_event_callback_t cb )
{
    rx_to_cb = cb;
}

static void dw3000_set_rx_err_cb( thuwb_chip_event_callback_t cb )
{
    rx_err_cb = cb;
}

static uint32_t curr_chip_status = 0;
static uint8_t curr_chip_status_valid = 0;

static uint8_t dw3000_check_status( thuwb_chip_status_t status )
{
    curr_chip_status = dwt_read_reg( SYS_STATUS_ID );

    if( ( status & THUWB_CHIP_STATUS_TX_SUCCESS ) && ( curr_chip_status & DWT_INT_TXFRS_BIT_MASK ) ) return 1;
    else if( ( status & THUWB_CHIP_STATUS_RX_SUCCESS ) && ( curr_chip_status & DWT_INT_RXFCG_BIT_MASK ) ) return 1;
    else if( ( status & THUWB_CHIP_STATUS_RX_PRE_TO ) && ( curr_chip_status & DWT_INT_RXPTO_BIT_MASK ) ) return 1;
    else if( ( status & THUWB_CHIP_STATUS_RX_SFD_TO ) && ( curr_chip_status & DWT_INT_RXSTO_BIT_MASK ) ) return 1;
    else if( ( status & THUWB_CHIP_STATUS_RX_PHR_ERR ) && ( curr_chip_status & DWT_INT_RXPHE_BIT_MASK ) ) return 1;
    else if( ( status & THUWB_CHIP_STATUS_RX_PSDU_ERR ) && ( curr_chip_status & DWT_INT_RXFSL_BIT_MASK ) ) return 1;
    else return 0;
}

static thuwb_chip_ret_code_t dw3000_clear_status()
{
    dwt_writesysstatuslo( 0xffffffff );
    return THUWB_CHIP_SUCCESS;
}

static thuwb_chip_ret_code_t dw3000_set_gpio( uint32_t val )
{
    dwt_setgpiovalue( val );
    return THUWB_CHIP_SUCCESS;
}

static void dw3000_isr( void )
{
    dwt_isr(); // DWT isr read the status reg and judge what event happened, clear the status reg after calling cb - WM, 20231114.
    return;
}

// Bypass the dw_probe - WM, 20231106.
static thuwb_chip_ret_code_t dw3000_init( ptr_thuwb_chip_t p, thuwb_chip_from_platform_t* p_platform, thuwb_chip_config_t* p_config )
{
    if( !p || !p_platform || !p_config ) return THUWB_CHIP_ARG_ERR;

    serial_write = p_platform->serial_write;
    serial_read = p_platform->serial_read;
    serial_write_with_crc = p_platform->serial_write_with_crc;
    sleep_us = p_platform->sleep_us;

    // Structure dw is required as dwt functions require it for reg access - WM, 20231114.
    dw->SPI = &_spi;
    dw->SPI->readfromspi = dw3000_serial_read;
    dw->SPI->writetospi = dw3000_serial_write;
    dw->SPI->writetospiwithcrc = dw3000_serial_write_with_crc;

    dw3000_transform_config( ( thuwb_chip_config_t* )p_config, &dw3000_config );

    uint32_t devId;
    uint8_t buf[sizeof(uint32_t)];
    uint8_t addr = 0;
    dw->SPI->readfromspi( sizeof(uint8_t), &addr, sizeof(buf), buf );
    devId = buf[3] << 24 | buf[2] << 16 | buf[1] << 8 | buf[0];

    if( devId != 0xDECA0312 ) return THUWB_CHIP_EXEC_ERR;

    dw->dwt_driver = ( struct dwt_driver_s* )&dw3000_driver;

    while (!dwt_checkidlerc()) /* Need to make sure DW IC is in IDLE_RC before proceeding */
    { };

    if (dwt_initialise(DWT_DW_INIT | DWT_READ_OTP_PID | DWT_READ_OTP_LID) == DWT_ERROR)
    {
        //test_run_info((unsigned char *)"INIT FAILED     ");
        while (1)
        { };
    }

    /* Enabling LEDs here for debug so that for each TX the D1 LED will flash on DW3000 red eval-shield boards. */

    dwt_setleds(DWT_LEDS_ENABLE| DWT_LEDS_INIT_BLINK) ;
    

    /* Configure DW IC. See NOTE 5 below. */
    if(dwt_configure( (dwt_config_t*)( &dw3000_config ) )) /* if the dwt_configure returns DWT_ERROR either the PLL or RX calibration has failed the host should reset the device */
    {
        //test_run_info((unsigned char *)"CONFIG FAILED     ");
        while (1)
        { };
    }

    /* Configure the TX spectrum parameters (power PG delay and PG Count) */
    if( ( (dwt_config_t*)( &dw3000_config ) )->chan == 5 )
    {
      dwt_txconfig_t tx_ops =
      {
          0x34,           /* PG delay. */
          0xfdfdfdfd,      /* TX power. */
          0x0             /*PG count*/
      };
      dwt_configuretxrf(&tx_ops);
    }
    else if( ( (dwt_config_t*)( &dw3000_config ) )->chan == 9 )
    {
      dwt_txconfig_t tx_ops =
      {
          0x34,           /* PG delay. */
          0xfefefefe,      /* TX power. */
          0x0             /*PG count*/
      };
      dwt_configuretxrf(&tx_ops);
    }

    dwt_setinterrupt(SYS_ENABLE_LO_TXFRS_ENABLE_BIT_MASK | SYS_ENABLE_LO_RXFCG_ENABLE_BIT_MASK | SYS_ENABLE_LO_RXFTO_ENABLE_BIT_MASK |
            SYS_ENABLE_LO_RXPTO_ENABLE_BIT_MASK | SYS_ENABLE_LO_RXPHE_ENABLE_BIT_MASK | SYS_ENABLE_LO_RXFCE_ENABLE_BIT_MASK |
            SYS_ENABLE_LO_RXFSL_ENABLE_BIT_MASK | SYS_ENABLE_LO_RXSTO_ENABLE_BIT_MASK, 0, DWT_ENABLE_INT);

    dwt_setrxtimeout(0);
    dwt_setpreambledetecttimeout(0);
    dwt_setrxaftertxdelay(0);

    /* Apply default antenna delay value. See NOTE 2 below. */
    dwt_setrxantennadelay(0);
    dwt_settxantennadelay(0);
		
    dwt_setgpiodir(0);
    dwt_setgpiovalue(0);
    
    dwt_setdblrxbuffmode(DBL_BUF_STATE_EN,DBL_BUF_MODE_MAN);  //Enable double buff - Manual mode
    dwt_configciadiag(DW_CIA_DIAG_LOG_MID);//Enable diagnostic mode - minimal

    memset( ( void* )p, 0, sizeof( thuwb_chip_t ) );
    dw->callbacks.cbRxOk = dw3000_rx_ok_cb_wrapper;
    dw->callbacks.cbRxTo = dw3000_rx_to_cb_wrapper;
    dw->callbacks.cbRxErr = dw3000_rx_err_cb_wrapper;
    dw->callbacks.cbTxDone = dw3000_tx_ok_cb_wrapper;
    tx_ok_cb = rx_ok_cb = rx_to_cb = rx_err_cb = NULL;
    chip_dw3000_channel_occupy_flag = 0;    // Channels are all available upon init - WM, 20231114.
    p->isr = dw3000_isr;
    p->check_status = dw3000_check_status;
    p->set_tx_ok_cb = dw3000_set_tx_ok_cb;
    p->set_rx_ok_cb = dw3000_set_rx_ok_cb;
    p->set_rx_to_cb = dw3000_set_rx_to_cb;
    p->set_rx_err_cb = dw3000_set_rx_err_cb;
    p->get_systime = dw3000_get_systime;
    p->get_available_rx_channel = dw3000_get_available_rx_channel;
    p->get_available_tx_channel = dw3000_get_available_tx_channel;
    p->return_rx_channel = dw3000_return_rx_channel;
    p->return_tx_channel = dw3000_return_tx_channel;

    memset( ( void* )&rx_channel, 0, sizeof( thuwb_chip_rx_channel_t ) );
    rx_channel.state = THUWB_CHIP_RX_CHANNEL_CONFIGURED | THUWB_CHIP_RX_CHANNEL_CLOSE;
    rx_channel.set_delayed_rx_time = dw3000_set_delayed_rx_time;
    rx_channel.set_preamble_timeout = dw3000_set_preamble_timeout;
    rx_channel.turn_on_rx = dw3000_turn_on_rx;
    rx_channel.start_rx = dw3000_start_rx;
    rx_channel.stop_rx = dw3000_stop_rx;
    rx_channel.get_rx_length = dw3000_get_rx_len;
    rx_channel.get_rx_stamp = dw3000_get_rx_stamp;
    rx_channel.get_rx_data = dw3000_get_rx_data;
    rx_channel.get_rx_pdoa = dw3000_get_pdoa;
    rx_channel.turn_off_rx = dw3000_turn_off_rx;

    memset( ( void* )&tx_channel, 0, sizeof( thuwb_chip_tx_channel_t ) );
    tx_channel.state = THUWB_CHIP_TX_CHANNEL_CONFIGURED | THUWB_CHIP_TX_CHANNEL_CLOSE;
    tx_channel.turn_on_tx = dw3000_turn_on_tx;
    tx_channel.set_delayed_tx_time = dw3000_set_delayed_tx_time;
    tx_channel.set_tx_data = dw3000_set_tx_data;
    tx_channel.set_tx_length = dw3000_set_tx_len;
    tx_channel.start_tx = dw3000_start_tx;
    tx_channel.start_tx_with_diag = dw3000_start_tx_with_diag;
    tx_channel.get_tx_stamp = dw3000_get_tx_stamp;
    tx_channel.turn_off_tx = dw3000_turn_off_tx;

    sleep_us( 200000 );
    dwt_forcetrxoff();

    return THUWB_CHIP_SUCCESS;
}

thuwb_chip_init_t thuwb_chip_init = dw3000_init;
