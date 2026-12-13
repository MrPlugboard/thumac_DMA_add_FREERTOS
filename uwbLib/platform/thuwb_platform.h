#ifndef THUWB_PLATFORM_
#define THUWB_PLATFORM_

#include <stdint.h>

typedef enum {
    THUWB_PLTFRM_SUCCESS,
    THUWB_PLTFRM_ARG_ERR,
    THUWB_PLTFRM_EXEC_ERR
} thuwb_platform_ret_code_t;

// Timer.
typedef enum
{
    TIMER_CHANNEL0_MATCH,
    TIMER_CHANNEL1_MATCH,
    TIMER_CHANNEL2_MATCH
} thuwb_platform_timer_event_t;

typedef void (*thuwb_platform_timer_callback_t) ( void*, thuwb_platform_timer_event_t, void* );

typedef struct
{
    void* private;  // Address of the time handler - WM, 20231103.
    void (*clear) ( void* );
    uint32_t (*us_to_tick) ( void*, uint32_t ); // The second param is us - WM, 20231103.
    void (*setup) ( void*, uint32_t, uint32_t );    // The 2nd param is channel id, the 3rd param is tick - WM, 20231103.
    void (*start) ( void* );
    void (*resume) ( void* );
    void (*pause) ( void* );
    void (*stop) ( void*, uint32_t ); // The 2nd param is channel id - WM, 20231103.
    void (*callback) ( void*, thuwb_platform_timer_event_t, void* );
    void (*setup_periodic) (void *timer_ptr, uint32_t ticks); /* Compare 0 clears in hardware. */
} thuwb_platform_timer_t, *ptr_thuwb_platform_timer_t;

// Serial chip port.
typedef struct
{
    void* private;  // Pointing to gpio pin id when serve as input, Pointing to handler when serve as output - WM, 20231103.
    void (*write) ( uint32_t header_len, uint8_t* header_buf, uint32_t body_len, uint8_t* body_buf );
    void (*write_with_crc) ( uint32_t header_len, uint8_t* header_buf, uint32_t body_len, uint8_t* body_buf, uint8_t crc );
    void (*read) ( uint32_t header_len, uint8_t* header_buf, uint32_t read_len, uint8_t* read_buf );
    uint8_t (*probe) ( void );    // Check whether the serial port is availble - WM, 20231103.
} thuwb_platform_serial_chip_port_t, *ptr_thuwb_platform_serial_chip_port_t;

// Parallel chip port.
typedef struct
{
    void* private;
    void (*write) ( uint32_t addr, uint32_t data );
    uint32_t (*read) ( uint32_t addr );
} thuwb_platform_parallel_chip_port_t, *ptr_thuwb_platform_parallel_chip_port_t;

// Mutex extract.
typedef struct
{
    void (*global_mutex_on) ( void );
    void (*global_mutex_off) ( void );
} thuwb_platform_mutex_t, *ptr_thuwb_platform_mutex_t;

// Chip event port extract.
typedef void (*thuwb_platform_chip_event_callback_t ) ( void );

typedef struct 
{
    void* private;  // Pointing to the intr gpio pin id as input - WM, 20231103.
    uint32_t (*get_event_status) ( void );
    void (*enable_event) ( void );
    void (*disable_event) ( void );
    thuwb_platform_chip_event_callback_t event_callback;
} thuwb_platform_chip_event_port_t, *ptr_thuwb_platform_chip_event_port_t;

// Host port extract.
typedef void (*thuwb_platform_host_port_callback_t) ( uint32_t len, uint8_t* buf );

typedef struct 
{
    void* private;  // Pointing to the intr threshold when serve as input - WM, 20231103.
    void (*put) ( uint32_t len, uint8_t* buf );
    void (*get) ( uint32_t len );
    void (*abort) ( void );
    uint8_t (*tx_idle) ( void );
    uint32_t (*rx_dropped_bytes)(void);
    thuwb_platform_host_port_callback_t callback;
} thuwb_platform_host_port_t, *ptr_thuwb_platform_host_port_t;

// Filesystem extract.
typedef uint8_t thuwb_platform_file_t;
typedef enum
{
    THUWB_PLATFORM_FILE_RD_ONLY = 0x01,
    THUWB_PLATFORM_FILE_WR_ONLY = 0x02,
    THUWB_PLATFORM_FILE_RDWR = 0x04,
    THUWB_PLATFORM_FILE_CREATE = 0x08,
    THUWB_PLATFORM_FILE_APPEND = 0x10
} thuwb_platform_file_open_flag_t;
typedef struct
{
    void* private;
    thuwb_platform_file_t (*fopen) ( const char*, thuwb_platform_file_open_flag_t );
    int32_t (*fread) ( thuwb_platform_file_t, uint8_t*, uint32_t );
    int32_t (*fwrite) ( thuwb_platform_file_t, uint8_t*, uint32_t );
    int32_t (*fclose) ( thuwb_platform_file_t );
} thuwb_platform_filesystem_t, *ptr_thuwb_platform_filesystem_t;

// Platform extract.
typedef enum
{
    THUWB_PLATFORM_AGC_MODE_AUTO = 0,
    THUWB_PLATFORM_AGC_MODE_FIX = 1
} thuwb_platform_agc_mode_t;

typedef enum
{
    THUWB_PLATFORM_ADC_FORMAT_COMP = 0,
    THUWB_PLATFORM_ADC_FORMAT_SIGN = 1
} thuwb_platform_adc_format_t;

typedef enum
{
    THUWB_PLATFORM_BAND_SEL_POSITIVE = 0,
    THUWB_PLATFORM_BAND_SEL_NEGATIVE = 1
} thuwb_platform_band_sel_t;

typedef struct
{
    uint32_t analog_gain : 16;
    uint32_t digital_gain : 16;
    uint32_t analog_agc_mode : 1;
    uint32_t digital_agc_mode : 1;
    uint32_t adc_out_format : 1;
    uint32_t adc_out_dc_remove : 1;
    uint32_t rf_mixer_band_sel : 1;
} thuwb_platform_params_t, *ptr_thuwb_platform_params_t;

typedef enum
{
    THUWB_PLATFORM_CLOCK_RATE_38M4,
    THUWB_PLATFORM_CLOCK_RATE_124M8
} thuwb_platform_clock_rate_t;

typedef struct
{
    void* private;
    thuwb_platform_ret_code_t (*init_timer) ( ptr_thuwb_platform_timer_t );
    thuwb_platform_ret_code_t (*init_serial_chip_port) ( ptr_thuwb_platform_serial_chip_port_t );
    thuwb_platform_ret_code_t (*init_parallel_chip_port) ( ptr_thuwb_platform_parallel_chip_port_t );
    thuwb_platform_ret_code_t (*init_mutex) ( ptr_thuwb_platform_mutex_t );
    thuwb_platform_ret_code_t (*init_chip_event_port) ( ptr_thuwb_platform_chip_event_port_t );
    thuwb_platform_ret_code_t (*init_host_port) ( ptr_thuwb_platform_host_port_t );
    thuwb_platform_ret_code_t (*init_filesystem) ( ptr_thuwb_platform_filesystem_t );

    void (*reset_chip) ( uint8_t );
    void (*sleep_us) ( uint32_t );
    void (*switch_clock) ( thuwb_platform_clock_rate_t );
    void (*config_pll) ( uint32_t, uint32_t );
    void (*config_adda) ( uint32_t, uint32_t );

    thuwb_platform_params_t params;
} thuwb_platform_t, *ptr_thuwb_platform_t;

typedef thuwb_platform_ret_code_t (*thuwb_platform_init_t) ( ptr_thuwb_platform_t p );

extern thuwb_platform_init_t thuwb_platform_init;   // From each specific platform imple - WM, 20231103.

#endif
