#ifndef THUWB_CHIP_
#define THUWB_CHIP_

#include <stdint.h>
#include "../platform/thuwb_platform.h"

typedef enum
{
    THUWB_CHIP_SUCCESS,
    THUWB_CHIP_ARG_ERR,
    THUWB_CHIP_EXEC_ERR
} thuwb_chip_ret_code_t;

typedef enum
{
    THUWB_CHIP_START_RX_IMMEDIATE,
    THUWB_CHIP_START_RX_DELAYED
} thuwb_chip_start_rx_mode_t;

typedef enum
{
    THUWB_CHIP_START_TX_IMMEDIATE,
    THUWB_CHIP_START_TX_DELAYED
} thuwb_chip_start_tx_mode_t;

typedef enum
{
    THUWB_CHIP_PREAMBLE_LEN_16,
    THUWB_CHIP_PREAMBLE_LEN_32,
    THUWB_CHIP_PREAMBLE_LEN_64,
    THUWB_CHIP_PREAMBLE_LEN_128,
    THUWB_CHIP_PREAMBLE_LEN_256,
    THUWB_CHIP_PREAMBLE_LEN_512,
    THUWB_CHIP_PREAMBLE_LEN_1024,
    THUWB_CHIP_PREAMBLE_LEN_2048,
    THUWB_CHIP_PREAMBLE_LEN_4096
} thuwb_chip_preamble_len_t;

typedef enum
{
    THUWB_CHIP_PREAMBLE_CODE_DS,
    THUWB_CHIP_PREAMBLE_CODE_HRP_31,
    THUWB_CHIP_PREAMBLE_CODE_HRP_127
} thuwb_chip_preamble_code_t;

typedef enum
{
    THUWB_CHIP_BITRATE_125K,
    THUWB_CHIP_BITRATE_250K,
    THUWB_CHIP_BITRATE_500K,
    THUWB_CHIP_BITRATE_1M,  
    THUWB_CHIP_BITRATE_2M,
    THUWB_CHIP_BITRATE_4M,
    THUWB_CHIP_BITRATE_8M,
    THUWB_CHIP_BITRATE_850K, // From here is for hrp - WM, 20231106.
    THUWB_CHIP_BITRATE_6M8
} thuwb_chip_bitrate_t;

typedef enum
{
    THUWB_CHIP_PHRMODE_STD,
    THUWB_CHIP_PHRMODE_EXT
} thuwb_chip_phr_mode_t;

typedef enum
{
    THUWB_CHIP_STS_MODE_OFF,
    THUWB_CHIP_STS_MODE_1
} thuwb_chip_sts_mode_t;

typedef enum
{
    THUWB_CHIP_ANT_SWITCH_OFF,
    THUWB_CHIP_ANT_SWITCH_ON
} thuwb_chip_ant_switch_mode_t;

typedef enum 
{
    THUWB_CHIP_CHANNEL_SEL_5,
    THUWB_CHIP_CHANNEL_SEL_9
} thuwb_chip_channel_sel_t;

typedef enum
{
    THUWB_CHIP_TX_SOURCE_SIGNAL,
    THUWB_CHIP_TX_SOURCE_WAVGEN
} thuwb_chip_tx_source_t;

typedef enum
{
    THUWB_CHIP_RX_SOURCE_RT,
    THUWB_CHIP_RX_SOURCE_REP
} thuwb_chip_rx_source_t;

typedef enum
{
    THUWB_CHIP_SYNC_PULSE_MODE_MASTER,
    THUWB_CHIP_SYNC_PULSE_MODE_SLAVE
} thuwb_chip_sync_pulse_mode_t;

typedef enum
{
    THUWB_CHIP_SFD_LEN_8,
    THUWB_CHIP_SFD_LEN_16
} thuwb_chip_sfd_len_t;

typedef struct
{
    thuwb_chip_channel_sel_t channel_sel;
    thuwb_chip_preamble_len_t preamble_len;
    thuwb_chip_preamble_code_t preamble_code;
    thuwb_chip_sfd_len_t sfd_len;
    thuwb_chip_bitrate_t bit_rate;
    thuwb_chip_phr_mode_t phr_mode;
    thuwb_chip_sts_mode_t sts_mode;
    thuwb_chip_ant_switch_mode_t ant_switch;

    // Other params such as PAC would be determined by signal params in terms of best performance - WM, 20231106.
} thuwb_chip_config_t, *ptr_thuwb_chip_config_t;

typedef void (*thuwb_chip_serial_write_t) ( uint32_t header_len, uint8_t* header_buf, uint32_t body_len, uint8_t* body_buf );
typedef void (*thuwb_chip_serial_read_t) ( uint32_t header_len, uint8_t* header_buf, uint32_t read_len, uint8_t* read_buf );
typedef void (*thuwb_chip_serial_write_with_crc_t) ( uint32_t header_len, uint8_t* header_buf, uint32_t body_len, uint8_t* body_buf, uint8_t crc );
typedef void (*thuwb_chip_parallel_write_t) ( uint32_t addr, uint32_t val );
typedef uint32_t (*thuwb_chip_parallel_read_t) ( uint32_t addr );
typedef void (*thuwb_chip_sleep_us_t) ( uint32_t );

// Specification of platform, including platform params and methods to access membus and delay - WM, 20231106.
typedef struct
{
    thuwb_platform_params_t* p_platform_params;
    thuwb_chip_serial_read_t serial_read;
    thuwb_chip_serial_write_t serial_write;
    thuwb_chip_serial_write_with_crc_t serial_write_with_crc;
    thuwb_chip_parallel_read_t parallel_read;
    thuwb_chip_parallel_write_t parallel_write;
    thuwb_chip_sleep_us_t sleep_us;
} thuwb_chip_from_platform_t;

typedef enum
{
    THUWB_CHIP_STATUS_TX_SUCCESS = 0x01,
    THUWB_CHIP_STATUS_RX_SUCCESS = 0x02,
    THUWB_CHIP_STATUS_RX_PRE_TO = 0x04,
    THUWB_CHIP_STATUS_RX_SFD_TO = 0x08,
    THUWB_CHIP_STATUS_RX_PHR_ERR = 0x10,
    THUWB_CHIP_STATUS_RX_PSDU_ERR = 0x20
} thuwb_chip_status_t;

typedef void (*thuwb_chip_event_callback_t) ( void* );

// For tx channel.
typedef struct
{
    thuwb_chip_channel_sel_t channel_sel;
    thuwb_chip_preamble_len_t preamble_len;
    thuwb_chip_preamble_code_t preamble_code;
    thuwb_chip_sfd_len_t sfd_len;
    thuwb_chip_bitrate_t bit_rate;
    thuwb_chip_phr_mode_t phr_mode;
    thuwb_chip_sts_mode_t sts_mode;
    thuwb_chip_ant_switch_mode_t ant_switch;
} thuwb_chip_channel_config_t;

typedef enum
{
    THUWB_CHIP_TX_CHANNEL_CLOSE = 0x00,
    THUWB_CHIP_TX_CHANNEL_OPEN = 0x01,
    THUWB_CHIP_TX_CHANNEL_RUNNING = 0x02,
    THUWB_CHIP_TX_CHANNEL_FINISH = 0x03,
    THUWB_CHIP_TX_CHANNEL_UNAVAILABLE = 0x40,
    THUWB_CHIP_TX_CHANNEL_CONFIGURED = 0x80,
} thuwb_chip_tx_channel_state_t;

typedef enum
{
    THUWB_CHIP_TX_CHANNEL_SUCCESS,
    THUWB_CHIP_TX_CHANNEL_FAILED
} thuwb_chip_tx_channel_resflag_t;

struct thuwb_chip_tx_channel_t;
typedef struct
{
    uint64_t command_stamp;
    uint32_t sys_status;
    uint32_t sys_state;
    uint8_t command_issued;
    uint8_t hpdwarn;
    uint8_t txerr;
} thuwb_chip_tx_start_diag_t;

typedef struct
{
    thuwb_chip_tx_channel_state_t state;
    thuwb_chip_tx_source_t source;
    thuwb_chip_channel_config_t config;
    thuwb_chip_ret_code_t (*config_channel) ( void*, thuwb_chip_channel_config_t* );   // Config the single channel - WM, 20231110.
    thuwb_chip_ret_code_t (*set_delayed_tx_time) ( void*, uint32_t );    // Higher 31bit - WM, 20231109.
    thuwb_chip_ret_code_t (*set_tx_source) ( void*, thuwb_chip_tx_source_t ); // From spreader or wave generator or something else - WM, 20231108.
    thuwb_chip_ret_code_t (*turn_on_tx) ( void* );
    thuwb_chip_ret_code_t (*set_tx_data) ( void*, uint8_t* buf, uint32_t len, uint32_t offset );
    thuwb_chip_ret_code_t (*set_tx_length) ( void*, uint32_t );
    thuwb_chip_ret_code_t (*start_tx) ( void*, thuwb_chip_start_tx_mode_t );
    thuwb_chip_ret_code_t (*get_tx_stamp) ( void*, int64_t* );
    thuwb_chip_ret_code_t (*turn_off_tx) ( void* );
    thuwb_chip_ret_code_t (*set_wave_gen) ( void*, uint8_t* );   // TX sourced from wave generator - WM, 20231108.
    thuwb_chip_tx_channel_resflag_t resflag;
    thuwb_chip_ret_code_t (*start_tx_with_diag)(void*, thuwb_chip_start_tx_mode_t,
                                              thuwb_chip_tx_start_diag_t*);
} thuwb_chip_tx_channel_t;

// For rx channel.
typedef enum
{
    THUWB_CHIP_RX_CHANNEL_CLOSE = 0x00,
    THUWB_CHIP_RX_CHANNEL_OPEN = 0x01,
    THUWB_CHIP_RX_CHANNEL_RUNNING = 0x02,
    THUWB_CHIP_RX_CHANNEL_FINISH = 0x03,
    THUWB_CHIP_RX_CHANNEL_UNAVAILABLE = 0x40,
    THUWB_CHIP_RX_CHANNEL_CONFIGURED = 0x80
} thuwb_chip_rx_channel_state_t;

typedef enum
{
    THUWB_CHIP_RX_CHANNEL_SUCCESS,
    THUWB_CHIP_RX_CHANNEL_DEC_ERR,
    THUWB_CHIP_RX_CHANNEL_TIMEOUT
} thuwb_chip_rx_channel_resflag_t;

typedef struct
{
    uint16_t* p_cir_i;
    uint16_t* p_cir_q;
    uint32_t pacc;
    uint32_t fp_index;
    uint32_t pp_index;
} thuwb_chip_rx_channel_statistics_t;

struct thuwb_chip_rx_channel_t;
typedef struct 
{
    thuwb_chip_rx_channel_state_t state;
    thuwb_chip_rx_source_t source;
    thuwb_chip_channel_config_t config;
    thuwb_chip_ret_code_t (*config_channel) ( void*, thuwb_chip_channel_config_t* );   // Config the single channel - WM, 20231110.
    thuwb_chip_ret_code_t (*set_delayed_rx_time) ( void*, uint32_t );    // Higher 31bit - WM, 20231109.
    thuwb_chip_ret_code_t (*set_rx_source) ( void*, thuwb_chip_rx_source_t );  // From adda or reply or something else - WM, 20231108.
    thuwb_chip_ret_code_t (*set_preamble_timeout) ( void*, uint32_t );   // Unit is us - WM, 20231106.
    thuwb_chip_ret_code_t (*set_sfd_timeout) ( void*, uint32_t );    // Unit is us - WM, 20231106.
    thuwb_chip_ret_code_t (*turn_on_rx) ( void* );
    thuwb_chip_ret_code_t (*start_rx) ( void*, thuwb_chip_start_rx_mode_t );
    thuwb_chip_ret_code_t (*stop_rx) ( void* );
    thuwb_chip_ret_code_t (*get_rx_length) ( void*, uint32_t* );
    thuwb_chip_ret_code_t (*get_rx_stamp) ( void*, int64_t* );
    thuwb_chip_ret_code_t (*get_rx_data) ( void*, uint8_t* buf, uint32_t len, uint32_t offset );
    thuwb_chip_ret_code_t (*get_rx_phase) ( void*, int32_t* ); // Dedicate for more than 3 antanna - WM, 20231114.
    thuwb_chip_ret_code_t (*get_rx_pdoa) ( void*, int32_t* );  // Dedicate for 2 antenna - WM, 20231114.
    thuwb_chip_ret_code_t (*turn_off_rx) ( void* );
    thuwb_chip_ret_code_t (*draw_statistics) ( void* );  // Load statistics from chip - WM, 20231110.
    thuwb_chip_rx_channel_statistics_t statistics;
    thuwb_chip_rx_channel_resflag_t resflag;    
} thuwb_chip_rx_channel_t;

// For chip.
typedef struct
{
    void* private;

    thuwb_chip_ret_code_t (*get_systime) ( int64_t* );    // Unit is 40bit tick - WM, 20231106.

    thuwb_chip_tx_channel_t* (*get_available_tx_channel) ( void );  // Get one free ( not get by other routine ) channel struct ptr - WM, 20231113.
    thuwb_chip_rx_channel_t* (*get_available_rx_channel) ( void );  // Get one free ( not get by other routine ) channel struct ptr - WM, 20231113.
    void (*return_tx_channel) ( thuwb_chip_tx_channel_t* ); // Return one channel got previously - WM, 20231113.
    void (*return_rx_channel) ( thuwb_chip_rx_channel_t* ); // Return one channel got previously - WM, 20231113.

    uint8_t (*check_status) ( thuwb_chip_status_t );
    thuwb_chip_ret_code_t (*clear_status) ( void );

    thuwb_chip_ret_code_t (*set_sync_pulse_mode) ( thuwb_chip_sync_pulse_mode_t );    // Master or Slave, as well as pulse width - WM, 20231113.
    thuwb_chip_ret_code_t (*get_next_sync_pulse_stamp) ( uint32_t* );    // Unit is 31bit systime - WM, 20231108.
    thuwb_chip_ret_code_t (*set_next_sync_pulse_stamp) ( uint32_t );    // Unit is 31bit systime - WM, 20231108.

    void (*reset) ( void ); // Try to keep the config and sync pulse value unchanged - WM, 20231110.
    thuwb_chip_ret_code_t (*config_chip) ( thuwb_chip_config_t* );  // Config all channels in the chip - WM, 20231110.

    thuwb_chip_ret_code_t (*set_gpio) ( uint32_t );

    void (*isr) ( void );   // ISR will be then provide to platform for IRQ registration - WM, 20231106.
    void (*set_tx_ok_cb) ( thuwb_chip_event_callback_t );
    void (*set_rx_ok_cb) ( thuwb_chip_event_callback_t );
    void (*set_rx_to_cb) ( thuwb_chip_event_callback_t );
    void (*set_rx_err_cb) ( thuwb_chip_event_callback_t );

    void (*write_reg) ( uint32_t address, uint32_t data );
    void (*write_reg_with_offset) ( uint32_t address, uint32_t offset, uint32_t length, uint32_t data );
    uint32_t (*read_reg) ( uint32_t address );
    uint32_t (*read_reg_with_offset) ( uint32_t address, uint32_t offset, uint32_t length );
} thuwb_chip_t, *ptr_thuwb_chip_t;

typedef thuwb_chip_ret_code_t (*thuwb_chip_init_t) ( thuwb_chip_t*, thuwb_chip_from_platform_t*, thuwb_chip_config_t* );

extern thuwb_chip_init_t thuwb_chip_init;   // This is defined per impl - WM, 20231106.

#endif
