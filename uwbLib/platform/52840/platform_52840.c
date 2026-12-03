#include <stdint.h>
#include <string.h>

#include "nordic_common.h"
#include "nrf.h"
#include "app_error.h"
#include "app_timer.h"
#include "app_util_platform.h"
#include "peer_manager.h"
#include "peer_manager_handler.h"
#include "ble_conn_state.h"
#include "nrf_pwr_mgmt.h"
#include "nrf_drv_clock.h"
#include "nrf_libuarte_drv.h"
#include "nrf_power.h"
#include "nrf_log.h"
#include "nrf_log_ctrl.h"
#include "nrf_log_default_backends.h"
#include "nrf_spim.h"
#include "ble_nus.h"
#include "ble_dfu.h"
/////////user include file
#include "icm426xx_user.h"
#include "rtc.h"
#include "uwbLib.h"
#include "adc.h"
#include "exti.h"
#include "uart.h"
#include "cmd_task.h"
#include "port_fs.h"
#include "wdt.h"
#include "user_ble_api.h"
#include "twi_user.h"
#include "drv_hrt.h"
#include "ms5837.h"
#include "si117x_functions.h"
#include "gd25qxx.h"

#include "../thuwb_platform.h"
#include "../thumac_diag.h"
#include "ring_buffer.h"

// For dedicated platform, Pin config is fixed, so just defined them as macros - WM, 20231106.
#define PLATFORM_52840_SCK_PIN          NRF_GPIO_PIN_MAP(1,2)
#define PLATFORM_52840_MISO_PIN         NRF_GPIO_PIN_MAP(1,6)
#define PLATFORM_52840_MOSI_PIN         NRF_GPIO_PIN_MAP(1,4)
#define PLATFORM_52840_SS_PIN           NRF_GPIO_PIN_MAP(0,23)
#define PLATFORM_52840_UWB_RST_PIN      NRF_GPIO_PIN_MAP(1,1)
#define PLATFORM_52840_UWB_IRQ_PIN      NRF_GPIO_PIN_MAP(0,25)

static void check_boot_loader(void)
{
	uint64_t readBootDataBuffer;
	user_read_flash(TAG_BOOTLOADER, (u8 *)&readBootDataBuffer, 8);
	if(readBootDataBuffer != 0xFFFFFFFFFFFFFFFF) //�ж��Ƿ���BootLoader����BootLoader������ַƫ��
	{
		ret_code_t err_code;
		// Initialize the async SVCI interface to bootloader before any interrupts are enabled.
		err_code = ble_dfu_buttonless_async_svci_init();
		APP_ERROR_CHECK(err_code);
	}
}

static void approtect_hw_disable(void)
{
    if ((NRF_UICR->APPROTECT & UICR_APPROTECT_PALL_Msk) !=
            (UICR_APPROTECT_PALL_HwDisabled << UICR_APPROTECT_PALL_Pos)) {

    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Wen;
    while (NRF_NVMC->READY == NVMC_READY_READY_Busy){}

    NRF_UICR->APPROTECT = ((NRF_UICR->APPROTECT & ~((uint32_t)UICR_APPROTECT_PALL_Msk)) |
                (UICR_APPROTECT_PALL_HwDisabled << UICR_APPROTECT_PALL_Pos));

    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Ren;
    while (NRF_NVMC->READY == NVMC_READY_READY_Busy){}
    }
}

static void log_init(void)
{
    uint32_t err_code = NRF_LOG_INIT(NULL);
    APP_ERROR_CHECK(err_code);

    NRF_LOG_DEFAULT_BACKENDS_INIT();
}

static void power_management_init(void)
{
    uint32_t err_code = nrf_pwr_mgmt_init();
    APP_ERROR_CHECK(err_code);
}

// For timer function imple.
static nrf_drv_timer_t nrf_timer_handler = NRF_DRV_TIMER_INSTANCE( 1 );
static thuwb_platform_timer_callback_t timer_callback = NULL;

static void platform_52840_timer_callback_wrapper( nrf_timer_event_t event_type, void* p_context )
{
    if( timer_callback )
    {
        switch ( event_type )
        {
        case NRF_TIMER_EVENT_COMPARE0:
            timer_callback( &nrf_timer_handler, TIMER_CHANNEL0_MATCH, p_context );
            break;
        case NRF_TIMER_EVENT_COMPARE1:
            timer_callback( &nrf_timer_handler, TIMER_CHANNEL1_MATCH, p_context );
            break;
        case NRF_TIMER_EVENT_COMPARE2:
            timer_callback( &nrf_timer_handler, TIMER_CHANNEL2_MATCH, p_context );
            break;
        default:
            break;
        }
    }
}

static void platform_52840_timer_setup_wrapper( void* timer_ptr, uint32_t channel, uint32 tick )
{
    switch ( channel )
    {
    case 0:
        nrfx_timer_compare( timer_ptr, NRF_TIMER_CC_CHANNEL0, tick, true );
        break;
    case 1:
        nrfx_timer_compare( timer_ptr, NRF_TIMER_CC_CHANNEL1, tick, true );
        break;
    case 2:
        nrfx_timer_compare( timer_ptr, NRF_TIMER_CC_CHANNEL2, tick, true );
        break;
    default:
        break;
    }
}

static void platform_52840_timer_stop_wrapper( void* timer_ptr, uint32_t channel )
{
    ( ( nrf_drv_timer_t* )timer_ptr )->p_reg->CC[ channel ] = 0;
    return;
}

thuwb_platform_ret_code_t platform_52840_init_timer( ptr_thuwb_platform_timer_t timer_ptr )
{
    if( !timer_ptr ) return THUWB_PLTFRM_ARG_ERR;
    uint32_t err_code;
    nrf_drv_timer_config_t timer_cfg = NRF_DRV_TIMER_DEFAULT_CONFIG;
    timer_cfg.interrupt_priority = 5;
    err_code = nrf_drv_timer_init( &nrf_timer_handler, &timer_cfg, platform_52840_timer_callback_wrapper );
    if( err_code != NRFX_SUCCESS ) return THUWB_PLTFRM_EXEC_ERR;

    timer_callback = timer_ptr->callback;
    timer_ptr->private = &nrf_timer_handler;
    timer_ptr->pause = nrfx_timer_pause;
    timer_ptr->resume = nrfx_timer_resume;
    timer_ptr->clear = nrfx_timer_clear;
    timer_ptr->us_to_tick = nrfx_timer_us_to_ticks;
    timer_ptr->setup = platform_52840_timer_setup_wrapper;
    timer_ptr->start = nrfx_timer_enable;
    timer_ptr->stop = platform_52840_timer_stop_wrapper;

    return THUWB_PLTFRM_SUCCESS;
}

// For serial port imple.
static nrfx_spim_t driver_spim3 = NRFX_SPIM_INSTANCE(3);
static uint8_t ss_pin = 0;
static uint8_t platform_52840_serial_chip_port_buffer[ 1024 ];

static void platform_52840_serial_chip_port_write( uint32_t header_len, uint8_t* header_buf, uint32_t body_len, uint8_t* body_buf )
{
    memcpy( platform_52840_serial_chip_port_buffer, header_buf, header_len );
    memcpy( platform_52840_serial_chip_port_buffer + header_len, body_buf, body_len );
    NVIC_DisableIRQ( TIMER1_IRQn );
    nrf_gpio_pin_clear( ss_pin );
    nrf_spim3_transfer( ss_pin, platform_52840_serial_chip_port_buffer, header_len + body_len, NULL, 0 );
    nrf_gpio_pin_set( ss_pin );
    NVIC_EnableIRQ( TIMER1_IRQn );
    return;
}

static void platform_52840_serial_chip_port_read( uint32_t header_len, uint8_t* header_buf, uint32_t read_len, uint8_t* read_buf )
{
    memcpy( platform_52840_serial_chip_port_buffer, header_buf, header_len );
    NVIC_DisableIRQ( TIMER1_IRQn );
    nrf_gpio_pin_clear( ss_pin );
    nrf_spim3_transfer( ss_pin, platform_52840_serial_chip_port_buffer, header_len, read_buf, read_len );
    nrf_gpio_pin_set( ss_pin );
    NVIC_EnableIRQ( TIMER1_IRQn );
    return;
}

static void platform_52840_serial_chip_port_write_with_crc( uint32_t header_len, uint8_t* header_buf, uint32_t body_len, uint8_t* body_buf, uint8_t crc )
{
    memcpy( platform_52840_serial_chip_port_buffer, header_buf, header_len );
    memcpy( platform_52840_serial_chip_port_buffer + header_len, body_buf, body_len );
    platform_52840_serial_chip_port_buffer[ header_len + body_len ] = crc;
    NVIC_DisableIRQ( TIMER1_IRQn );
    nrf_gpio_pin_clear( ss_pin );
    nrf_spim3_transfer( ss_pin, platform_52840_serial_chip_port_buffer, header_len + body_len + 1, NULL, 0 );
    nrf_gpio_pin_set( ss_pin );
    NVIC_EnableIRQ( TIMER1_IRQn );
    return;
}

thuwb_platform_ret_code_t platform_52840_init_serial_chip_port( ptr_thuwb_platform_serial_chip_port_t p )
{
    if( !p || !p->private ) return THUWB_PLTFRM_ARG_ERR;

    uint8_t* pins = p->private;
    nrfx_spim_uninit( &driver_spim3 );
    nrf_delay_ms(10);
    
    nrfx_spim_config_t  driver_spi_config = NRFX_SPIM_DEFAULT_CONFIG;
    driver_spi_config.sck_pin = PLATFORM_52840_SCK_PIN;
    driver_spi_config.mosi_pin = PLATFORM_52840_MOSI_PIN;
    driver_spi_config.miso_pin = PLATFORM_52840_MISO_PIN;
    ss_pin = driver_spi_config.ss_pin = PLATFORM_52840_SS_PIN;
    driver_spi_config.irq_priority = NRFX_SPIM_DEFAULT_CONFIG_IRQ_PRIORITY;
    driver_spi_config.frequency = NRF_SPIM_FREQ_32M;
    driver_spi_config.mode = NRF_SPIM_MODE_0;
    if( nrfx_spim_init( &driver_spim3, &driver_spi_config, NULL, NULL ) != NRFX_SUCCESS ) return THUWB_PLTFRM_EXEC_ERR;
    nrf_gpio_cfg_output( ss_pin );
    nrf_gpio_pin_set( ss_pin );

    p->private = &driver_spim3;
    p->write = platform_52840_serial_chip_port_write;
    p->read = platform_52840_serial_chip_port_read;
    p->write_with_crc = platform_52840_serial_chip_port_write_with_crc;
    return THUWB_PLTFRM_SUCCESS;
}

// For mutex imple.
static void platform_52840_mutex_on()
{
    __asm("CPSID  I");
}

static void platform_52840_mutex_off()
{
    __asm("CPSIE  I");
}

thuwb_platform_ret_code_t platform_52840_init_mutex( ptr_thuwb_platform_mutex_t p )
{
    if( !p ) return THUWB_PLTFRM_ARG_ERR;
    p->global_mutex_off = platform_52840_mutex_on;
    p->global_mutex_off = platform_52840_mutex_off;
    return THUWB_PLTFRM_SUCCESS;
}

// For chip event port imple.
static nrf_drv_gpiote_pin_t chip_event_pin = 0;
thuwb_platform_chip_event_callback_t chip_event_callback = NULL;

static void platform_52840_chip_event_callback_wrapper( nrf_drv_gpiote_pin_t pin, nrf_gpiote_polarity_t action )
{
    if( pin == chip_event_pin && chip_event_callback != NULL )
    {
        chip_event_callback();
    }
}

static uint32_t platform_52840_get_chip_event_status()
{
    return nrf_gpio_pin_read( chip_event_pin );
}

static void platform_52840_enable_chip_event()
{
    nrf_drv_gpiote_in_event_enable( chip_event_pin, true );
}

static void platform_52840_disable_chip_event()
{
    nrf_drv_gpiote_in_event_disable( chip_event_pin );
}

thuwb_platform_ret_code_t platform_52840_init_chip_event_port( ptr_thuwb_platform_chip_event_port_t p )
{
    if( !p || !p->private ) return THUWB_PLTFRM_ARG_ERR;

    chip_event_pin = PLATFORM_52840_UWB_IRQ_PIN;
    chip_event_callback = p->event_callback;
    
    ret_code_t err_code;
    err_code = nrf_drv_gpiote_init();
    if( err_code != NRFX_SUCCESS ) return THUWB_PLTFRM_EXEC_ERR;
    nrf_drv_gpiote_in_config_t in_config1 = GPIOTE_CONFIG_IN_SENSE_LOTOHI(true);
    in_config1.pull = NRF_GPIO_PIN_PULLDOWN;
    err_code = nrf_drv_gpiote_in_init(chip_event_pin, &in_config1, platform_52840_chip_event_callback_wrapper);
    if( err_code != NRFX_SUCCESS ) return THUWB_PLTFRM_EXEC_ERR;
    nrf_drv_gpiote_in_event_disable(chip_event_pin);

    p->get_event_status = platform_52840_get_chip_event_status;
    p->enable_event = platform_52840_enable_chip_event;
    p->disable_event = platform_52840_disable_chip_event;

    nrf_drv_gpiote_in_event_enable(chip_event_pin, true);

    return THUWB_PLTFRM_SUCCESS;
}

// TIMER3 counts RXDRDY without interrupts; ENDRX is the RAM ownership boundary.
#define UART_RX_DMA_SIZE 2048U
#define UART_RX_DMA_COUNT 4U
NRF_LIBUARTE_DRV_DEFINE(host_uart, 0, 3);
static uint8_t uart_rx_dma[UART_RX_DMA_COUNT][UART_RX_DMA_SIZE];
static uint8_t uart_rx_dma_used[UART_RX_DMA_COUNT];
static uint8_t uart_rx_needs_buffer;
static uint32_t uart_rx_last_pin_count;
volatile uint32_t uart_rx_gap_epoch;
static volatile uint32_t uart_rx_dropped_bytes;
static volatile uint32_t uart_rx_errors;
static volatile uint32_t uart_rx_overrun_bytes;
static volatile uint8_t uart_rx_restart_needed;

#define UART_TX_RING_SIZE       4096U
#define UART_TX_FRAME_COUNT       64U
#define UART_TX_FRAME_MAX UWB_PACKET_SIZE
#define UART_TX_CHUNK_MAX       255U

static uint8_t uart_tx_ring[UART_TX_RING_SIZE];
static uint16_t uart_tx_frame_len[UART_TX_FRAME_COUNT];
static uint8_t uart_tx_frame_ready[UART_TX_FRAME_COUNT];
static uint8_t uart_tx_dma_buf[UART_TX_CHUNK_MAX];
static uint16_t uart_tx_head;
static uint16_t uart_tx_tail;
static uint16_t uart_tx_bytes;
static uint8_t uart_tx_frame_head;
static uint8_t uart_tx_frame_tail;
static uint8_t uart_tx_frame_count;
static uint8_t uart_tx_busy;
static uint16_t uart_tx_frame_offset;
static uint8_t uart_tx_chunk_len;
static volatile uint32_t uart_tx_dropped_frames;
static volatile uint32_t uart_tx_start_errors;

static void uart_tx_start_next(void)
{
    uint8_t nested;
    uint16_t len;
    uint16_t i;
    uint16_t pos;
    ret_code_t err;

    app_util_critical_region_enter(&nested);
    if (uart_tx_busy || uart_tx_frame_count == 0U)
    {
        app_util_critical_region_exit(nested);
        return;
    }

    if (uart_tx_frame_ready[uart_tx_frame_tail] == 0U)
    {
        app_util_critical_region_exit(nested);
        return;
    }
    len = (uint16_t)(uart_tx_frame_len[uart_tx_frame_tail] - uart_tx_frame_offset);
    if (len > UART_TX_CHUNK_MAX) len = UART_TX_CHUNK_MAX;
    pos = (uint16_t)((uart_tx_tail + uart_tx_frame_offset) % UART_TX_RING_SIZE);
    uart_tx_chunk_len = (uint8_t)len;
    uart_tx_busy = 1U;
    app_util_critical_region_exit(nested);

    for (i = 0U; i < len; ++i)
    {
        uart_tx_dma_buf[i] = uart_tx_ring[pos];
        pos = (uint16_t)((pos + 1U) % UART_TX_RING_SIZE);
    }
    err = nrf_libuarte_drv_tx(&host_uart, uart_tx_dma_buf, len);
    if (err != NRF_SUCCESS)
    {
        app_util_critical_region_enter(&nested);
        uart_tx_busy = 0U;
        uart_tx_start_errors++;
        thumac_diag.uart_start_errors++;
        app_util_critical_region_exit(nested);
    }
}

static void uart_tx_enqueue(uint32_t len, const uint8_t *buf)
{
    uint8_t nested;
    uint8_t slot;
    uint16_t pos;
    uint32_t i;

    app_util_critical_region_enter(&nested);
    if (len > UART_TX_FRAME_MAX ||
        len > UART_TX_RING_SIZE - uart_tx_bytes ||
        uart_tx_frame_count == UART_TX_FRAME_COUNT)
    {
        uart_tx_dropped_frames++;
        thumac_diag.uart_dropped_frames++;
        app_util_critical_region_exit(nested);
        return;
    }

    pos = uart_tx_head;
    slot = uart_tx_frame_head;
    uart_tx_head = (uint16_t)((uart_tx_head + len) % UART_TX_RING_SIZE);
    uart_tx_bytes = (uint16_t)(uart_tx_bytes + len);
    uart_tx_frame_len[slot] = (uint16_t)len;
    uart_tx_frame_ready[slot] = 0U;
    uart_tx_frame_head = (uint8_t)((slot + 1U) % UART_TX_FRAME_COUNT);
    uart_tx_frame_count++;
    app_util_critical_region_exit(nested);

    for (i = 0U; i < len; ++i)
    {
        uart_tx_ring[pos] = buf[i];
        pos = (uint16_t)((pos + 1U) % UART_TX_RING_SIZE);
    }
    app_util_critical_region_enter(&nested);
    uart_tx_frame_ready[slot] = 1U;
    app_util_critical_region_exit(nested);
    uart_tx_start_next();
}

static void uart_tx_complete(void)
{
    uint8_t nested;
    uint16_t len;

    app_util_critical_region_enter(&nested);
    if (uart_tx_busy)
    {
        uart_tx_frame_offset = (uint16_t)(uart_tx_frame_offset + uart_tx_chunk_len);
        if (uart_tx_frame_offset == uart_tx_frame_len[uart_tx_frame_tail])
        {
            len = uart_tx_frame_len[uart_tx_frame_tail];
            uart_tx_tail = (uint16_t)((uart_tx_tail + len) % UART_TX_RING_SIZE);
            uart_tx_bytes = (uint16_t)(uart_tx_bytes - len);
            uart_tx_frame_tail = (uint8_t)((uart_tx_frame_tail + 1U) % UART_TX_FRAME_COUNT);
            uart_tx_frame_count--;
            uart_tx_frame_offset = 0U;
        }
        uart_tx_busy = 0U;
    }
    app_util_critical_region_exit(nested);
    uart_tx_start_next();
}

static uint8_t platform_52840_host_port_tx_idle(void)
{
    uint8_t nested;
    uint8_t idle;

    app_util_critical_region_enter(&nested);
    idle = (uart_tx_frame_count == 0U && uart_tx_busy == 0U);
    app_util_critical_region_exit(nested);
    return idle;
}

static uint8_t *uart_rx_alloc_buffer(void)
{
    uint32_t i;
    for (i = 0; i < UART_RX_DMA_COUNT; ++i)
    {
        if (!uart_rx_dma_used[i])
        {
            uart_rx_dma_used[i] = 1;
            return uart_rx_dma[i];
        }
    }
    return NULL;
}

static void uart_rx_free_buffer(uint8_t *buffer)
{
    uint32_t i;
    for (i = 0; i < UART_RX_DMA_COUNT; ++i)
    {
        if (buffer == uart_rx_dma[i])
        {
            uart_rx_dma_used[i] = 0;
            return;
        }
    }
    uart_rx_errors++;
}

static void uart_rx_provide_buffer(void)
{
    uint8_t *buffer = uart_rx_alloc_buffer();
    if (buffer)
    {
        nrf_libuarte_drv_rx_buf_rsp(&host_uart, buffer, UART_RX_DMA_SIZE);
        uart_rx_needs_buffer = 0;
    }
    else
    {
        uart_rx_needs_buffer = 1;
    }
}

static void platform_52840_uart_event_handler(void *p_context, nrf_libuarte_drv_evt_t *p_evt)
{
    (void)p_context;
    switch (p_evt->type)
    {
        case NRF_LIBUARTE_DRV_EVT_RX_BUF_REQ:
            uart_rx_provide_buffer();
            break;
        case NRF_LIBUARTE_DRV_EVT_RX_DATA:
        {
            uint8_t nested;
            uint32_t written;
            if (uart_rx_restart_needed)
            {
                uart_rx_dropped_bytes += p_evt->data.rxtx.length;
            }
            else if (p_evt->data.rxtx.length)
            {
                app_util_critical_region_enter(&nested);
                if (ring_buf_free_space(&uart_ring_buf) >= p_evt->data.rxtx.length)
                {
                    written = ring_buf_put(&uart_ring_buf, p_evt->data.rxtx.p_data,
                                           p_evt->data.rxtx.length);
                    uart_rx_dropped_bytes += p_evt->data.rxtx.length - written;
                }
                else
                {
                    // A gap invalidates any partial packet already in the ring.
                    uart_rx_dropped_bytes += p_evt->data.rxtx.length + ring_buf_len(&uart_ring_buf);
                    ring_buf_clr(&uart_ring_buf);
                    uart_rx_gap_epoch++;
                }
                app_util_critical_region_exit(nested);
            }
            uart_rx_free_buffer(p_evt->data.rxtx.p_data);
            if (uart_rx_needs_buffer) uart_rx_provide_buffer();
            break;
        }
        case NRF_LIBUARTE_DRV_EVT_ERROR:
            uart_rx_errors++;
            ring_buf_clr(&uart_ring_buf);
            uart_rx_gap_epoch++;
            uart_rx_restart_needed = 1;
            break;
        case NRF_LIBUARTE_DRV_EVT_OVERRUN_ERROR:
            uart_rx_overrun_bytes += p_evt->data.overrun_err.overrun_length;
            ring_buf_clr(&uart_ring_buf);
            uart_rx_gap_epoch++;
            uart_rx_restart_needed = 1;
            break;
        case NRF_LIBUARTE_DRV_EVT_TX_DONE:
            uart_tx_complete();
            break;
        default:
            break;
    }
}

static void platform_52840_host_port_get( uint32_t len )
{
    uint32_t pin_count;
    uint8_t nested;
    (void)len;

    if (uart_rx_restart_needed)
    {
        uint8_t *first_buffer;
        nrf_libuarte_drv_config_t uart_cfg = {
            .rx_pin = RX_PIN_NUMBER,
            .tx_pin = TX_PIN_NUMBER,
            .cts_pin = CTS_PIN_NUMBER,
            .rts_pin = RTS_PIN_NUMBER,
            .hwfc = NRF_UARTE_HWFC_DISABLED,
            .parity = NRF_UARTE_PARITY_EXCLUDED,
            .baudrate = NRF_UARTE_BAUDRATE_460800,
            .pullup_rx = false,
            .irq_priority = APP_IRQ_PRIORITY_LOW_MID,
            .rx_poll_mode = true,
        };

        nrf_libuarte_drv_uninit(&host_uart);
        memset(uart_rx_dma_used, 0, sizeof(uart_rx_dma_used));
        uart_rx_needs_buffer = 0;
        uart_rx_last_pin_count = 0;
        uart_rx_restart_needed = 0;
        uart_tx_busy = 0;
        if (nrf_libuarte_drv_init(&host_uart, &uart_cfg,
                                 platform_52840_uart_event_handler, NULL) == NRF_SUCCESS)
        {
            first_buffer = uart_rx_alloc_buffer();
            if (first_buffer)
                (void)nrf_libuarte_drv_rx_start(&host_uart, first_buffer,
                                                UART_RX_DMA_SIZE, false);
        }
        if (!host_uart.ctrl_blk->p_cur_rx)
            uart_rx_restart_needed = 1;
        if (host_uart.ctrl_blk->enabled && !uart_tx_busy)
            uart_tx_start_next();
        return;
    }

    // TIMER3 only tells us that a byte reached RXD. It is not a DMA write
    // pointer. Cutting the buffer produces ENDRX, whose AMOUNT is definitive.
    app_util_critical_region_enter(&nested);
    nrf_timer_task_trigger(host_uart.timer.p_reg, NRF_TIMER_TASK_CAPTURE3);
    pin_count = host_uart.timer.p_reg->CC[3];
    if (pin_count != uart_rx_last_pin_count)
    {
        if (nrf_libuarte_drv_rx_cut(&host_uart) == NRF_SUCCESS)
            uart_rx_last_pin_count = pin_count;
    }
    app_util_critical_region_exit(nested);
}

static void platform_52840_host_port_put( uint32_t len, uint8* buf )
{
    if( !buf || len == 0 ) return;
    uart_tx_enqueue(len, buf);
}

static void platform_52840_host_port_abort()
{
    // Continuous RX has no per-request transaction to abort.
}

static thuwb_platform_ret_code_t platform_52840_init_host_port( ptr_thuwb_platform_host_port_t p )
{
    nrf_libuarte_drv_config_t uart_cfg = {
        .rx_pin = RX_PIN_NUMBER,
        .tx_pin = TX_PIN_NUMBER,
        .cts_pin = CTS_PIN_NUMBER,
        .rts_pin = RTS_PIN_NUMBER,
        .hwfc = NRF_UARTE_HWFC_DISABLED,
        .parity = NRF_UARTE_PARITY_EXCLUDED,
        .baudrate = NRF_UARTE_BAUDRATE_460800,
        // Match the previous UART pin configuration.
        .pullup_rx = false,
        .irq_priority = APP_IRQ_PRIORITY_LOW_MID,
        .rx_poll_mode = true,
    };
    uint8_t *first_buffer;

    if( !p || !p->private ) return THUWB_PLTFRM_ARG_ERR;
    if (nrf_libuarte_drv_init(&host_uart, &uart_cfg,
                             platform_52840_uart_event_handler, NULL) != NRF_SUCCESS)
        return THUWB_PLTFRM_EXEC_ERR;
    first_buffer = uart_rx_alloc_buffer();
    if (!first_buffer || nrf_libuarte_drv_rx_start(&host_uart, first_buffer,
                                                   UART_RX_DMA_SIZE, false) != NRF_SUCCESS)
        return THUWB_PLTFRM_EXEC_ERR;

    p->put = platform_52840_host_port_put;
    p->get = platform_52840_host_port_get;
    p->abort = platform_52840_host_port_abort;
    p->tx_idle = platform_52840_host_port_tx_idle;

    return THUWB_PLTFRM_SUCCESS;
}

// For filesystem imple.
static int platform_52840_lfs_deskio_read( const struct lfs_config *c, lfs_block_t block, lfs_off_t off, void *buffer, lfs_size_t size )
{
    user_read_flash( c->block_size * block + off + FLASH_START_ADDR,(uint8_t *)buffer,size );
	return LFS_ERR_OK;
}

static int platform_52840_lfs_deskio_prog( const struct lfs_config *c, lfs_block_t block, lfs_off_t off, const void *buffer, lfs_size_t size )
{
    user_write_flash( c->block_size * block + off + FLASH_START_ADDR,(uint32_t *) buffer,size );
	return LFS_ERR_OK;
}

static int platform_52840_lfs_deskio_erase( const struct lfs_config *c, lfs_block_t block )
{
    user_erase_page_flash( c->block_size * block + FLASH_START_ADDR,1 );
	return LFS_ERR_OK;
}

static int platform_52840_lfs_deskio_sync( const struct lfs_config *c )
{
    return LFS_ERR_OK;
}

static const struct lfs_config cfg_flash = {
	// block device operations
	.read  = platform_52840_lfs_deskio_read,
	.prog  = platform_52840_lfs_deskio_prog,
	.erase = platform_52840_lfs_deskio_erase,
	.sync  = platform_52840_lfs_deskio_sync,

	// block device configuration
	.read_size = 128,
	.prog_size = 128,
	.block_size = FLASH_PAGE_SIZE,
	.block_count = FLASH_SECTOR_SIZE/FLASH_PAGE_SIZE,
	.cache_size = 256,
	.lookahead_size = 256,
	.block_cycles = 500,
};

static lfs_t lfs_flash;
static lfs_file_t file_flash[ 3 ];
static uint8_t file_valid[ 3 ];

static thuwb_platform_file_t platform_52840_fopen( const char* filename, thuwb_platform_file_open_flag_t flag )
{
    enum lfs_open_flags lfs_flag;
    
    if( flag & THUWB_PLATFORM_FILE_RD_ONLY ) lfs_flag = LFS_O_RDONLY;
    else if( flag & THUWB_PLATFORM_FILE_WR_ONLY ) lfs_flag = LFS_O_WRONLY;
    else if( flag & THUWB_PLATFORM_FILE_RDWR ) lfs_flag = LFS_O_RDWR;
    else return THUWB_PLTFRM_ARG_ERR;

    if( flag & THUWB_PLATFORM_FILE_CREATE )  lfs_flag |= LFS_O_CREAT;
    
    if( flag & THUWB_PLATFORM_FILE_APPEND ) lfs_flag |= LFS_O_APPEND;

    lfs_file_open( &lfs_flash, &file_flash[0], filename, lfs_flag );    // Temp only support one file opened - WM, 20231107.
    file_valid[ 0 ] = lfs_flag;

    return 0;
}

static void platform_52840_fread( thuwb_platform_file_t file, uint8_t* buf, uint32_t len )
{
    if( file == 0 && file_valid[ 0 ] != 0 )
    {
        lfs_file_read( &lfs_flash, &file_flash[0], buf, len );
    }
    return;
}

static void platform_52840_fwrite( thuwb_platform_file_t file, uint8_t* buf, uint32_t len )
{
    if( file == 0 && file_valid[ 0 ] != 0 )
    {
        if( !( file_valid[ 0 ] & LFS_O_APPEND ) ) lfs_file_rewind( &lfs_flash, &file_flash[ 0 ] );

        lfs_file_write( &lfs_flash, &file_flash[ 0 ], buf, len );
    }
    return;
}

static void platform_52840_fclose( thuwb_platform_file_t file )
{
    if( file == 0 && file_valid[ 0 ] != 0 )
    {
        lfs_file_close( &lfs_flash, &file_flash[ 0 ] );
        file_valid[ 0 ] = 0;
    }
    return;
}


static thuwb_platform_ret_code_t platform_52840_init_filesystem( thuwb_platform_filesystem_t* p )
{
    if( !p ) return THUWB_PLTFRM_ARG_ERR;
    
    mm_init( tiny_pool, POOL_HEAP_SIZE );
    uint8_t err = lfs_mount( &lfs_flash, &cfg_flash );
    if( err )
    {
        lfs_format( &lfs_flash, &cfg_flash );
        lfs_mount( &lfs_flash, &cfg_flash );
    }

    memset( ( void* )file_valid, 0, 3 * sizeof( uint8_t ) );

    p->fopen = platform_52840_fopen;
    p->fread = platform_52840_fread;
    p->fwrite = platform_52840_fwrite;
    p->fclose = platform_52840_fclose;

    return THUWB_PLTFRM_SUCCESS;
}

// For platform imple.
static void platform_52840_reset_chip( uint8_t pin )
{
    nrf_gpio_cfg_output( pin );
    nrf_gpio_pin_clear( pin );
    nrf_delay_ms( 2 );
    nrf_gpio_cfg_input( pin, NRF_GPIO_PIN_NOPULL );
    nrf_delay_ms( 2 );
}

static void platform_52840_sleep_us( uint32_t us )
{
    nrf_delay_us( us );
}

static thuwb_platform_ret_code_t platform_52840_init( ptr_thuwb_platform_t p )
{
    if( !p || !p->private ) return THUWB_PLTFRM_ARG_ERR;

    uint8_t* ptr_in = p->private;

    memset( ( void* )p, 0, sizeof( thuwb_platform_t ) );

    check_boot_loader();
    //approtect_hw_disable();
    log_init();
    lfclk_config();
    app_timers_init();
    user_fstorage_init();
    cmds_init();
    clocks_start();
    user_gpio_init(0);
    rtc_config();
    power_management_init();

    p->init_timer = platform_52840_init_timer;
    p->init_serial_chip_port = platform_52840_init_serial_chip_port;
    p->init_parallel_chip_port = NULL;
    p->init_mutex = platform_52840_init_mutex;
    p->init_chip_event_port = platform_52840_init_chip_event_port;
    p->init_host_port = platform_52840_init_host_port;
    p->init_filesystem = platform_52840_init_filesystem;

    p->reset_chip = platform_52840_reset_chip;
    p->sleep_us = platform_52840_sleep_us;

    nrf_gpio_cfg_output( PLATFORM_52840_UWB_RST_PIN );
    nrf_gpio_pin_clear( PLATFORM_52840_UWB_RST_PIN );
    nrf_delay_ms( 2 );
    nrf_gpio_cfg_input( PLATFORM_52840_UWB_RST_PIN, NRF_GPIO_PIN_NOPULL );
    nrf_delay_ms( 2 );

    return THUWB_PLTFRM_SUCCESS;
}

thuwb_platform_init_t thuwb_platform_init = platform_52840_init;
