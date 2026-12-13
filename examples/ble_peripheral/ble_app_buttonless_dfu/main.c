/*
	��λ���ɷ�ʱ��
	�豸����λ�ֻ�
	���ߣ�Ф��ʥ
*/

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "nordic_common.h"
#include "nrf.h"
#include "app_error.h"
#include "app_timer.h"
#include "peer_manager.h"
#include "peer_manager_handler.h"
#include "ble_conn_state.h"
#include "nrf_pwr_mgmt.h"
#include "nrf_drv_clock.h"
#include "nrf_power.h"
#include "nrf_log.h"
#include "nrf_log_ctrl.h"
#include "nrf_log_default_backends.h"
#include "nrf_spim.h"
#include "nrf_flash.h"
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
// #include "port_fs.h"

#include "wdt.h"
#include "user_ble_api.h"

#include "twi_user.h"
#include "drv_hrt.h"
#include "ms5837.h"

#include "si117x_functions.h"

#include "gd25qxx.h"

#include <deca_spi.h>
#include <deca_device_api.h>
#include <deca_vals.h>
#include <deca_regs.h>

#include "tdma_mac_firmware.h"
#include "thumac_diag.h"
#include "rand_rgrsp_comm.h"
#include "uwb_report.h"

#include "thuwb_platform.h"
#include "thuwb_chip.h"

#include "nrf_drv_clock.h"
#include <bsp.h>
#include "nrf_log_ctrl.h"
#include "nrf_log_default_backends.h"
#include "nrf_queue.h"
#include "spi.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "thumac_profile.h"
#define PROFILE_TASK_HANDLE(handle) (thumac_task_timing_enabled ? &(handle) : NULL)


//////////

#define SEC_PARAM_BOND                  1                                           /**< Perform bonding. */
#define SEC_PARAM_MITM                  0                                           /**< Man In The Middle protection not required. */
#define SEC_PARAM_LESC                  0                                           /**< LE Secure Connections not enabled. */
#define SEC_PARAM_KEYPRESS              0                                           /**< Keypress notifications not enabled. */
#define SEC_PARAM_IO_CAPABILITIES       BLE_GAP_IO_CAPS_NONE                        /**< No I/O capabilities. */
#define SEC_PARAM_OOB                   0                                           /**< Out Of Band data not available. */
#define SEC_PARAM_MIN_KEY_SIZE          7                                           /**< Minimum encryption key size. */
#define SEC_PARAM_MAX_KEY_SIZE          16                                          /**< Maximum encryption key size. */

void idle_state_handle_user(void);

/**@brief Function for handling Peer Manager events.
 *
 * @param[in] p_evt  Peer Manager event.
 */
static void pm_evt_handler(pm_evt_t const * p_evt)
{
    pm_handler_on_pm_evt(p_evt);
    pm_handler_flash_clean(p_evt);
}

/**@brief Function for the Power manager.
 */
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


/**@brief Function for handling the idle state (main loop).
 *
 * @details If there is no pending log operation, then sleep until next the next event occurs.
 */
static void idle_state_handle(void)
{
    if (NRF_LOG_PROCESS() == false)
    {
        nrf_pwr_mgmt_run();
    }
}


/**@brief Function for application main entry.
 */

/*
`spi ��һ��libray���еĴ���
 �����趨�Ĳ�����Ҫ���Լ���ֵ��
 ͷ�ļ�������Ҫ����̫������ͷ�ļ�������ֻ���������Ŀ⼴��
icm40607: max SPI speeds:24M
todo��
*/

dwt_config_t config = {
    5,               /* Channel number. */
    DWT_PLEN_128,    /* Preamble length. Used in TX only. */
    DWT_PAC8,        /* Preamble acquisition chunk size. Used in RX only. */
    9,               /* TX preamble code. Used in TX only. */
    9,               /* RX preamble code. Used in RX only. */
    1,               /* 0 to use standard 8 symbol SFD, 1 to use non-standard 8 symbol, 2 for non-standard 16 symbol SFD and 3 for 4z 8 symbol SDF type */
		#ifdef LOW_BIT_RATE
		DWT_BR_850K,
		#else
    DWT_BR_6M8,      /* Data rate. */
		#endif
    DWT_PHRMODE_EXT, /* PHY header mode. */
    DWT_PHRRATE_STD, /* PHY header rate. */
    0,   /* SFD timeout (preamble length + 1 + SFD length - PAC size). Used in RX only. */
    DWT_STS_MODE_1 | DWT_STS_MODE_SDC,
    DWT_STS_LEN_128,  /* STS length, see allowed values in Enum dwt_sts_lengths_e */
    DWT_PDOA_M3      /* PDOA mode off */
};

uint32_t timer = 0;
char rxbuf[UWB_USER_DATA_LEN], txbuf[UWB_USER_DATA_LEN]= {0xAA, 0x55 ,0xA5, 0x5A};
char role = ROLE_ANCHOR;

void check_boot_loader(void)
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

void approtect_hw_disable(void)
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

static nrf_drv_timer_t nrf_timer = NRF_DRV_TIMER_INSTANCE( 1 );

void perform_uwb_reset( void* config_ptr )
{
    //port_set_dw_ic_spi_fastrate();
		
    /* Reset DW IC */
	
		dwt_probe();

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
    if(dwt_configure( (dwt_config_t*)config_ptr )) /* if the dwt_configure returns DWT_ERROR either the PLL or RX calibration has failed the host should reset the device */
    {
        //test_run_info((unsigned char *)"CONFIG FAILED     ");
        while (1)
        { };
    }

    /* Configure the TX spectrum parameters (power PG delay and PG Count) */
    if( ( (dwt_config_t*)config_ptr )->chan == 5 )
    {
      dwt_txconfig_t tx_ops =
      {
          0x34,           /* PG delay. */
          0xfdfdfdfd,      /* TX power. */
          0x0             /*PG count*/
      };
      dwt_configuretxrf(&tx_ops);
    }
    else if( ( (dwt_config_t*)config_ptr )->chan == 9 )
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

    /* Install DW IC IRQ handler. */
    //port_set_dwic_isr(dwt_isr);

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

    // #if STS_SW == 1
    // dwt_write8bitoffsetreg( STS_CONFIG_LO_ID, 0, 0x4C );  // TODO : STS causes increment in ranging noise std.
    // #endif

    nrf_delay_ms(200);
    dwt_forcetrxoff();
}

uint32 start_sys_time, end_sys_time;

		uint8 buf[ 128 ];
		int64 rmark;
		float clkDrift;

thuwb_platform_t thuwb_platform;
thuwb_platform_timer_t thuwb_platform_timer;
thuwb_platform_serial_chip_port_t thuwb_platform_serial_chip_port;
thuwb_platform_parallel_chip_port_t thuwb_platform_parallel_chip_port;
thuwb_platform_mutex_t thuwb_platform_mutex;
thuwb_platform_chip_event_port_t thuwb_platform_chip_event_port;
thuwb_platform_host_port_t thuwb_platform_host_port;
thuwb_platform_parallel_chip_port_t thuwb_platform_parallel_chip_port;
thuwb_platform_filesystem_t thuwb_platform_filesystem;

void uart_block_tx( uint8* addr, uint16 len )
{
    if( thuwb_platform_host_port.put ) thuwb_platform_host_port.put( len, addr );
}

void uart_tx( uint8 ch )
{
    uart_block_tx( &ch, 1 );
}

thuwb_chip_config_t thuwb_chip_config = 
{
  .channel_sel = THUWB_CHIP_CHANNEL_SEL_5,
  .preamble_len = THUWB_CHIP_PREAMBLE_LEN_128,
  .preamble_code = THUWB_CHIP_PREAMBLE_CODE_HRP_31,
  #ifdef LOW_BIT_RATE
  .bit_rate = THUWB_CHIP_BITRATE_850K,
  #else
  .bit_rate = THUWB_CHIP_BITRATE_6M8,
  #endif
  .phr_mode = THUWB_CHIP_PHRMODE_EXT,
  .sts_mode = THUWB_CHIP_STS_MODE_1,
  .ant_switch = THUWB_CHIP_ANT_SWITCH_ON
};

thuwb_chip_from_platform_t thuwb_chip_from_platform;
thuwb_chip_t thuwb_chip;

static nrf_drv_timer_t nrf_timer_for_IMU_uarte = NRF_DRV_TIMER_INSTANCE( 2 );
static SemaphoreHandle_t imu_tick;
volatile uint32_t uwb_event_overflow;
thumac_diag_counters_t thumac_diag;
thumac_profile_t thumac_profile = {
    .uwb_init = {.min_cycles = UINT32_MAX},
    .tdma_calc = {.min_cycles = UINT32_MAX},
    .imu = {.min_cycles = UINT32_MAX},
    .uwb_report = {.min_cycles = UINT32_MAX},
    .uart_cmd = {.min_cycles = UINT32_MAX}
};
static TaskHandle_t uwb_calc_handle, imu_handle, uwb_report_handle, uart_cmd_handle;
static thumac_profile_task_clock_t uwb_calc_clock, imu_clock;
static thumac_profile_task_clock_t uwb_report_clock, uart_cmd_clock;
static thumac_profile_task_clock_t idle_clock;
static TaskHandle_t idle_handle;
static uintptr_t previous_task;
static volatile uint32_t task_switch_count;

static thumac_profile_task_clock_t *profile_clock_for(uintptr_t task)
{
    if (task == (uintptr_t)uwb_calc_handle) return &uwb_calc_clock;
    if (task == (uintptr_t)imu_handle) return &imu_clock;
    if (task == (uintptr_t)uwb_report_handle) return &uwb_report_clock;
    if (task == (uintptr_t)uart_cmd_handle) return &uart_cmd_clock;
    /* FreeRTOS creates the Idle task when starting the scheduler. */
    if (idle_handle == NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
        idle_handle = xTaskGetIdleTaskHandle();
    if (idle_handle != NULL && task == (uintptr_t)idle_handle) return &idle_clock;
    return NULL;
}

void thumac_profile_switch_out(uintptr_t task)
{
    thumac_profile_task_clock_t *clock = profile_clock_for(task);
    previous_task = task;
    if (clock)
        clock->total_cycles += (uint32_t)(DWT->CYCCNT - clock->started_cycles);
}

void thumac_profile_switch_in(uintptr_t task)
{
    thumac_profile_task_clock_t *clock = profile_clock_for(task);
    if (previous_task != task) ++task_switch_count;
    if (clock) clock->started_cycles = DWT->CYCCNT;
}

static uint64_t profile_task_now(thumac_profile_task_clock_t *clock)
{
    uint64_t total;
    taskENTER_CRITICAL();
    /* The first task can start before the scheduler calls SWITCHED_IN. */
    if (clock->started_cycles == 0U) clock->started_cycles = DWT->CYCCNT;
    total = clock->total_cycles + (uint32_t)(DWT->CYCCNT - clock->started_cycles);
    taskEXIT_CRITICAL();
    return total;
}

static inline thumac_profile_sample_t profile_begin(thumac_profile_task_clock_t *clock)
{
    thumac_profile_sample_t start = {0, 0};
    if (thumac_task_timing_enabled) {
        start.switches = task_switch_count;
        start.cycles = profile_task_now(clock);
    }
    return start;
}

static inline void profile_end(thumac_profile_slot_t *slot,
                               thumac_profile_task_clock_t *clock,
                               thumac_profile_sample_t start)
{
    if (thumac_task_timing_enabled) {
        uint64_t elapsed = profile_task_now(clock) - start.cycles;
        thumac_profile_record(slot, elapsed, task_switch_count != start.switches);
    }
}

thumac_profile_sample_t thumac_profile_uwb_begin(void)
{
    return profile_begin(&uwb_calc_clock);
}

void thumac_profile_uwb_end(thumac_profile_slot_t *slot, thumac_profile_sample_t start)
{
    profile_end(slot, &uwb_calc_clock, start);
}

static void uwb_irq_from_isr(void)
{
    thumac_diag.chip_irq_events++;
    /* Drain the hardware IRQ and capture completions for the TDMA MAC task. */
    while (thuwb_platform_chip_event_port.get_event_status &&
           thuwb_platform_chip_event_port.get_event_status()) {
        thumac_diag.chip_service_calls++;
        thuwb_chip.isr();
    }
}


static void IMU_uarte_timer_event_handler( nrf_timer_event_t event_type, void* p_context )
{
		switch ( event_type )
		{
		case NRF_TIMER_EVENT_COMPARE0:
                if (imu_tick) {
                    BaseType_t woken = pdFALSE;
                    (void)xSemaphoreGiveFromISR(imu_tick, &woken);
                    portYIELD_FROM_ISR(woken);
                }
				break;
		default:
				break;
		}
}

static void IMU_uarte_timer_init()
{
		uint32_t time_ms=UARTE_IMU_TIME_MS;
		uint32_t time_ticks;
		nrf_drv_timer_config_t timer_cfg = NRF_DRV_TIMER_DEFAULT_CONFIG;
		nrf_drv_timer_init( &nrf_timer_for_IMU_uarte, &timer_cfg, IMU_uarte_timer_event_handler );
		/* Convert using the prescaler configured by timer initialization. */
		time_ticks = nrfx_timer_ms_to_ticks(&nrf_timer_for_IMU_uarte,time_ms);
		nrfx_timer_extended_compare(&nrf_timer_for_IMU_uarte, NRF_TIMER_CC_CHANNEL0, time_ticks, NRF_TIMER_SHORT_COMPARE0_CLEAR_MASK, true); 
}

void IMU_TIMER_START()
{
	IMU_uarte_timer_init();
	nrfx_timer_enable(&nrf_timer_for_IMU_uarte);
}

static void uwb_calc_task(void *arg)
{
    tdma_calc_task(arg);
}
static void imu_task(void *arg)
{
    (void)arg;
    IMU_TIMER_START();
    for (;;) {
        if (xSemaphoreTake(imu_tick, portMAX_DELAY) == pdTRUE) {
            if (cmd_ota_requested() || cmd_config_reset_requested()) vTaskSuspend(NULL);
            if (!(thumac_uart_outputs & THUMAC_UART_IMU)) continue;
            thumac_profile_sample_t timing_start = profile_begin(&imu_clock);
            get_imu_data(thuwb_platform_host_port.put);
            profile_end(&thumac_profile.imu, &imu_clock, timing_start);
        }
    }
}
static void uwb_report_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (cmd_ota_requested() || cmd_config_reset_requested()) vTaskSuspend(NULL);
        if (uwb_report_check_ready()) {
            uint8_t output_enabled = (thumac_uart_outputs & THUMAC_UART_UWB) != 0;
            thumac_profile_sample_t timing_start = profile_begin(&uwb_report_clock);
            thumac_diag.report_calls++;
#ifndef USE_BLE
            uwb_report_fillin_remains_and_send(SELECT_MSG_TYPE,
                output_enabled ? thuwb_platform_host_port.put : NULL);
#else
            uwb_report_fillin_remains_and_send(SELECT_MSG_TYPE,
                output_enabled ? ble_or_uart_printf : NULL);
            if (output_enabled) tx_ble_handler();
#endif
            profile_end(&thumac_profile.uwb_report, &uwb_report_clock, timing_start);
        }
        vTaskDelay(1);
    }
}
static void thumac_diag_put_u32(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
    dst[2] = (uint8_t)(value >> 16);
    dst[3] = (uint8_t)(value >> 24);
}

static uint32_t *thumac_diag_take_tx_lead(uint32_t *dst, volatile thumac_tx_lead_window_t *window)
{
    const uint32_t samples = window->samples;
    uint32_t i;
    *dst++ = samples;
    for (i = 0; i < TDMA_TX_LEAD_COUNT; ++i) {
        *dst++ = samples ? (uint32_t)window->min_lead[i] : 0U;
        *dst++ = samples ? (uint32_t)window->max_lead[i] : 0U;
    }
    for (i = 0; i < TDMA_TX_LEAD_COUNT - 1U; ++i)
        *dst++ = samples ? (uint32_t)window->max_elapsed[i] : 0U;
    return dst;
}

static uint32_t *thumac_diag_put_tx_cycles(uint32_t *dst,
    const volatile thumac_tx_lead_window_t *window, uint32_t first, uint32_t end)
{
    const uint32_t samples = window->samples;
    uint32_t i;
    for (i = first; i < end; ++i) {
        *dst++ = samples ? window->sum_cycles[i] / samples : 0U;
        *dst++ = samples ? window->max_cycles[i] : 0U;
    }
    return dst;
}

static void thumac_diag_send(void)
{
    uint32_t words[THUMAC_DIAG_WORD_COUNT];
    uint8_t frame[THUMAC_DIAG_FRAME_SIZE];
    uint32_t i, checksum = 0;
    uint32_t *lead_words;
    uint64_t max_sync_error_ticks;
    uint32_t uptime_ticks = xTaskGetTickCount();
    uint32_t timer_ticks_per_ms = thuwb_platform_timer.us_to_tick(
        thuwb_platform_timer.private, 1000U);
    static uint8_t sequence;

    /* One short snapshot per second; no formatting or UART access in an ISR. */
    taskENTER_CRITICAL();
    words[0] = THUMAC_DIAG_VERSION;
    words[1] = uptime_ticks;
    words[2] = thumac_diag.timer0_events;
    words[3] = thumac_diag.timer1_events;
    words[4] = thumac_diag.timer_rx_pending;
    words[5] = thumac_diag.timer_tx_attempts;
    words[6] = thumac_diag.timer_tx_failures;
    words[7] = thumac_diag.mac_tx_attempts;
    words[8] = thumac_diag.mac_tx_failures;
    words[9] = thumac_diag.tx_ok;
    words[10] = thumac_diag.rx_timeouts;
    words[11] = thumac_diag.rx_errors;
    words[12] = thumac_diag.chip_irq_events;
    words[13] = thumac_diag.chip_service_calls;
    words[14] = thumac_diag.max_chip_queue_cycles;
    words[15] = thumac_diag.max_timer0_cycles;
    words[16] = thumac_diag.superframes;
    words[17] = thumac_diag.report_calls;
    words[18] = thumac_diag.uart_dropped_frames;
    words[19] = thumac_diag.uart_start_errors;
    words[20] = uwb_event_overflow;
    words[21] = thumac_diag.max_timer0_entry_late_ticks;
    words[22] = thumac_diag.max_failed_entry_late_ticks;
    words[23] = thumac_diag.max_timer0_pre_tx_cycles;
    words[24] = thumac_diag.max_failed_pre_tx_cycles;
    words[25] = thumac_diag.max_timer0_start_tx_cycles;
    words[26] = thumac_diag.max_failed_start_tx_cycles;
    words[27] = thumac_diag.failed_tx_stage_mask;
    words[28] = timer_ticks_per_ms;
    words[29] = (uint32_t)uwb_config.id;
    words[30] = tdma_mac_sync_device_id();
    words[31] = thumac_diag.tdma_tx_slots;
    words[32] = thumac_diag.tdma_tx_warmup;
    words[33] = thumac_diag.tdma_tx_no_sync;
    words[34] = thumac_diag.tdma_tx_no_target;
    words[35] = thumac_diag.tdma_tx_unlocked;
    words[36] = thumac_diag.tdma_tx_bad_lead;
    words[37] = thumac_diag.tdma_ref_rx;
    words[38] = thumac_diag.tdma_resync_failures;
    words[39] = thumac_diag.tdma_root_rebases;
    max_sync_error_ticks = thumac_diag.tdma_max_sync_error_ticks;
    for (i = 0; i < TDMA_TX_STAGE_COUNT; ++i)
        words[41U + i] = thumac_diag.tdma_tx_stage_failures[i];
    words[46] = thumac_diag.tdma_tx_hpdwarn;
    words[47] = thumac_diag.tdma_tx_txerr;
    words[48] = thumac_diag.tdma_tx_last_fail_status;
    words[49] = thumac_diag.tdma_tx_last_fail_state;
    lead_words = thumac_diag_take_tx_lead(&words[50], &thumac_diag.tdma_tx_accepted);
    thumac_diag_take_tx_lead(lead_words, &thumac_diag.tdma_tx_rejected);
    lead_words = thumac_diag_put_tx_cycles(&words[68], &thumac_diag.tdma_tx_accepted,
        0, TDMA_TX_CYCLES_READ_CLOCK);
    lead_words = thumac_diag_put_tx_cycles(lead_words, &thumac_diag.tdma_tx_rejected,
        0, TDMA_TX_CYCLES_READ_CLOCK);
    lead_words = thumac_diag_put_tx_cycles(lead_words, &thumac_diag.tdma_tx_accepted,
        TDMA_TX_CYCLES_READ_CLOCK, TDMA_TX_CYCLE_STAGE_COUNT);
    thumac_diag_put_tx_cycles(lead_words, &thumac_diag.tdma_tx_rejected,
        TDMA_TX_CYCLES_READ_CLOCK, TDMA_TX_CYCLE_STAGE_COUNT);
    thumac_diag.tdma_tx_accepted.samples = 0U;
    thumac_diag.tdma_tx_rejected.samples = 0U;
    words[116] = (uint32_t)thumac_diag.tdma_reference_rate_ppm;
    words[117] = thumac_diag.tdma_reference_rate_updates;
    words[118] = thumac_diag.tdma_antenna_rx_ok[0];
    words[119] = thumac_diag.tdma_antenna_rx_error[0];
    words[120] = thumac_diag.tdma_antenna_rx_ok[1];
    words[121] = thumac_diag.tdma_antenna_rx_error[1];
    thumac_diag.tdma_max_sync_error_ticks = 0;
    thumac_diag.max_chip_queue_cycles = 0;
    thumac_diag.max_timer0_cycles = 0;
    thumac_diag.max_timer0_entry_late_ticks = 0;
    thumac_diag.max_failed_entry_late_ticks = 0;
    thumac_diag.max_timer0_pre_tx_cycles = 0;
    thumac_diag.max_failed_pre_tx_cycles = 0;
    thumac_diag.max_timer0_start_tx_cycles = 0;
    thumac_diag.max_failed_start_tx_cycles = 0;
    thumac_diag.failed_tx_stage_mask = 0;
    taskEXIT_CRITICAL();

    frame[0] = 0xeb;
    frame[1] = 0x90;
    words[40] = (uint32_t)((double)max_sync_error_ticks / 63897.6);
    frame[2] = (uint8_t)(THUMAC_DIAG_FRAME_SIZE - 4U);
    frame[3] = (uint8_t)((THUMAC_DIAG_FRAME_SIZE - 4U) >> 8U);
    for (i = 0; i < THUMAC_DIAG_WORD_COUNT; ++i)
        thumac_diag_put_u32(&frame[4U + 4U * i], words[i]);
    frame[THUMAC_DIAG_FRAME_SIZE - 4U] = THUMAC_DIAG_TYPE;
    frame[THUMAC_DIAG_FRAME_SIZE - 3U] = 1;
    frame[THUMAC_DIAG_FRAME_SIZE - 2U] = sequence++;
    for (i = 2; i < THUMAC_DIAG_FRAME_SIZE - 1U; ++i)
        checksum += frame[i];
    frame[THUMAC_DIAG_FRAME_SIZE - 1U] = (uint8_t)checksum;
    thuwb_platform_host_port.put(sizeof(frame), frame);
}

static void thumac_profile_put_u32(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
    dst[2] = (uint8_t)(value >> 16);
    dst[3] = (uint8_t)(value >> 24);
}

static void thumac_profile_send(void)
{
    const thumac_profile_slot_t *slots[THUMAC_PROFILE_SLOT_COUNT] = {
        &thumac_profile.uwb_init, &thumac_profile.tdma_calc,
        &thumac_profile.imu, &thumac_profile.uwb_report,
        &thumac_profile.uart_cmd
    };
    uint32_t words[THUMAC_PROFILE_WORD_COUNT];
    uint8_t frame[THUMAC_PROFILE_FRAME_SIZE];
    uint64_t idle_cycles;
    uint32_t i, checksum = 0;
    static uint8_t sequence;

    /* Interrupts and task switches cannot change a slot during this copy. */
    taskENTER_CRITICAL();
    words[0] = THUMAC_PROFILE_VERSION;
    words[1] = xTaskGetTickCount();
    for (i = 0; i < THUMAC_PROFILE_SLOT_COUNT; ++i) {
        uint32_t first = 2U + i * THUMAC_PROFILE_WORDS_PER_SLOT;
        uint64_t total = slots[i]->total_cycles;
        words[first] = slots[i]->calls;
        words[first + 1U] = (uint32_t)total;
        words[first + 2U] = (uint32_t)(total >> 32);
        words[first + 3U] = slots[i]->min_cycles;
        words[first + 4U] = slots[i]->max_cycles;
        words[first + 5U] = slots[i]->task_switched_calls;
    }
    /* The UART task is current, so the Idle task's latest slice is complete. */
    idle_cycles = idle_clock.total_cycles;
    words[THUMAC_PROFILE_IDLE_WORD_INDEX] = (uint32_t)idle_cycles;
    words[THUMAC_PROFILE_IDLE_WORD_INDEX + 1U] = (uint32_t)(idle_cycles >> 32);
    taskEXIT_CRITICAL();

    frame[0] = 0xeb;
    frame[1] = 0x90;
    frame[2] = (uint8_t)(THUMAC_PROFILE_FRAME_SIZE - 4U);
    frame[3] = (uint8_t)((THUMAC_PROFILE_FRAME_SIZE - 4U) >> 8);
    for (i = 0; i < THUMAC_PROFILE_WORD_COUNT; ++i)
        thumac_profile_put_u32(&frame[4U + 4U * i], words[i]);
    frame[THUMAC_PROFILE_FRAME_SIZE - 4U] = THUMAC_PROFILE_TYPE;
    frame[THUMAC_PROFILE_FRAME_SIZE - 3U] = 1;
    frame[THUMAC_PROFILE_FRAME_SIZE - 2U] = sequence++;
    for (i = 2; i < THUMAC_PROFILE_FRAME_SIZE - 1U; ++i)
        checksum += frame[i];
    frame[THUMAC_PROFILE_FRAME_SIZE - 1U] = (uint8_t)checksum;
    thuwb_platform_host_port.put(sizeof(frame), frame);
}

static void stop_measurements_and_drain_uart(void)
{
    TickType_t started = xTaskGetTickCount();
    const TickType_t drain_timeout = pdMS_TO_TICKS(1500);

    /* Stop new measurements while queued UART bytes finish sending. */
    if (thuwb_platform_timer.pause && thuwb_platform_timer.private)
        thuwb_platform_timer.pause(thuwb_platform_timer.private);
    if (thuwb_platform_chip_event_port.disable_event)
        thuwb_platform_chip_event_port.disable_event();
    tdma_mac_request_stop();
    nrfx_timer_pause(&nrf_timer_for_IMU_uarte);

    /* The command parser has already queued "CMD PASS!". */
    while (thuwb_platform_host_port.tx_idle &&
           !thuwb_platform_host_port.tx_idle() &&
           (TickType_t)(xTaskGetTickCount() - started) < drain_timeout) {
        feed_wdt_user();
        vTaskDelay(1);
    }

}

static void ota_start_application_ble(void)
{
    stop_measurements_and_drain_uart();
    user_ble_init();
    for (;;) {
        user_adv_ble();
        feed_wdt_user();
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void uart_cmd_task(void *arg)
{
    uint8 buf[COMM_PKG_MIN_SIZE << 2];
    uint16 len;
    TickType_t last_diag = xTaskGetTickCount();
    TickType_t last_profile = thumac_task_timing_enabled ? xTaskGetTickCount() : 0;
    (void)arg;
    for (;;) {
        thumac_profile_sample_t timing_start = profile_begin(&uart_cmd_clock);
        taskENTER_CRITICAL();
        len = ring_buf_len(&rand_rgrsp_comm_dout_ringbuffer);
        if (len > sizeof(buf)) len = sizeof(buf);
        if (len) len = ring_buf_get(&rand_rgrsp_comm_dout_ringbuffer, buf, len);
        taskEXIT_CRITICAL();
        if ((thumac_uart_outputs & THUMAC_UART_UWB) && len)
            thuwb_platform_host_port.put(len, buf);
        cmds_task();
        if (cmd_config_reset_requested()) {
            stop_measurements_and_drain_uart();
            NVIC_SystemReset();
        }
        if (cmd_ota_requested()) ota_start_application_ble();
        profile_end(&thumac_profile.uart_cmd, &uart_cmd_clock, timing_start);
        if ((thumac_uart_outputs & THUMAC_UART_DIAG) &&
            (TickType_t)(xTaskGetTickCount() - last_diag) >= pdMS_TO_TICKS(1000)) {
            last_diag = xTaskGetTickCount();
            thumac_diag_send();
        }
        if (thumac_task_timing_enabled &&
            (TickType_t)(xTaskGetTickCount() - last_profile) >= pdMS_TO_TICKS(1000)) {
            last_profile = xTaskGetTickCount();
            thumac_profile_send();
        }
        vTaskDelay(1);
    }
}
static void start_tasks(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    imu_tick = xSemaphoreCreateBinary();
    APP_ERROR_CHECK(imu_tick ? NRF_SUCCESS : NRF_ERROR_NO_MEM);
    spim1_rtos_init();
    rand_rgrsp_comm_rtos_init();
    /* The DW3000 SPI adapter uses a 1 KiB scratch buffer on the caller's stack. */
    APP_ERROR_CHECK(xTaskCreate(tdma_mac_task, "tdma_mac", 640, NULL, 6, NULL) == pdPASS ? NRF_SUCCESS : NRF_ERROR_NO_MEM);
    APP_ERROR_CHECK(xTaskCreate(uwb_calc_task, "uwb_calc", 1024, NULL, 5, PROFILE_TASK_HANDLE(uwb_calc_handle)) == pdPASS ? NRF_SUCCESS : NRF_ERROR_NO_MEM);
    APP_ERROR_CHECK(xTaskCreate(imu_task, "imu", 384, NULL, 3, PROFILE_TASK_HANDLE(imu_handle)) == pdPASS ? NRF_SUCCESS : NRF_ERROR_NO_MEM);
    APP_ERROR_CHECK(xTaskCreate(uwb_report_task, "uwb_report", 384, NULL, 2, PROFILE_TASK_HANDLE(uwb_report_handle)) == pdPASS ? NRF_SUCCESS : NRF_ERROR_NO_MEM);
    APP_ERROR_CHECK(xTaskCreate(uart_cmd_task, "uart_cmd", 768, NULL, 1, PROFILE_TASK_HANDLE(uart_cmd_handle)) == pdPASS ? NRF_SUCCESS : NRF_ERROR_NO_MEM);
}
void vApplicationMallocFailedHook(void) { APP_ERROR_HANDLER(NRF_ERROR_NO_MEM); }
void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task; (void)name;
    APP_ERROR_HANDLER(NRF_ERROR_NO_MEM);
}

int main(void)
{
		bsp_board_init(BSP_INIT_LEDS);

    uint8 params[ 6 ];
    thuwb_platform.private = params;
    thuwb_platform_init( &thuwb_platform );

    if( thuwb_platform.init_mutex )
    {
      thuwb_platform.init_mutex( &thuwb_platform_mutex );
    }
    else
    {
      memset( ( void* )&thuwb_platform_mutex, 0, sizeof( thuwb_platform_mutex_t ) );
    }

    if( thuwb_platform.init_host_port ) {
      thuwb_platform_host_port.private = params;
      thuwb_platform.init_host_port( &thuwb_platform_host_port );
    }
    else
    {
      memset( ( void* )&thuwb_platform_host_port, 0, sizeof( thuwb_platform_host_port_t ) );
    }

    if( thuwb_platform.init_serial_chip_port ) {
      thuwb_platform_serial_chip_port.private = params;
      thuwb_platform.init_serial_chip_port( &thuwb_platform_serial_chip_port );
    }
    else
    {
      memset( ( void* )&thuwb_platform_serial_chip_port, 0, sizeof( thuwb_platform_serial_chip_port_t ) );
    }

    if( thuwb_platform.init_timer ) {
      // Sample TDMA phase at the timer compare before waking the MAC task.
      thuwb_platform_timer.callback = tdma_mac_timer_cb;
      thuwb_platform.init_timer( &thuwb_platform_timer );
    }
    else
    {
      memset( ( void* )&thuwb_platform_timer, 0, sizeof( thuwb_platform_timer_t ) );
    }

    if( thuwb_platform.init_parallel_chip_port )
    {
      thuwb_platform.init_parallel_chip_port( &thuwb_platform_parallel_chip_port );
    }
    else
    {
      memset( ( void* )&thuwb_platform_parallel_chip_port, 0, sizeof( thuwb_platform_parallel_chip_port_t ) );
    }

    thuwb_chip_from_platform.p_platform_params = &thuwb_platform.params;
    thuwb_chip_from_platform.serial_read = thuwb_platform_serial_chip_port.read;
    thuwb_chip_from_platform.serial_write = thuwb_platform_serial_chip_port.write;
    thuwb_chip_from_platform.serial_write_with_crc = thuwb_platform_serial_chip_port.write_with_crc;
    thuwb_chip_from_platform.parallel_read = thuwb_platform_parallel_chip_port.read;
    thuwb_chip_from_platform.parallel_write = thuwb_platform_parallel_chip_port.write;
    thuwb_chip_from_platform.sleep_us = thuwb_platform.sleep_us;
    thuwb_chip_init( &thuwb_chip, &thuwb_chip_from_platform, &thuwb_chip_config );

    if( thuwb_platform.init_chip_event_port ) 
    {
      thuwb_platform_chip_event_port.private = params;
      thuwb_platform_chip_event_port.event_callback = uwb_irq_from_isr;
      thuwb_platform.init_chip_event_port( &thuwb_platform_chip_event_port );
    }
    else
    {
      memset( ( void* )&thuwb_platform_chip_event_port, 0, sizeof( thuwb_platform_chip_event_port_t ) );
    }
    
    if( thuwb_platform.init_filesystem )
    {
      thuwb_platform_filesystem.private = params;
      thuwb_platform.init_filesystem( &thuwb_platform_filesystem );
    }
    else
    {
      memset( ( void* )&thuwb_platform_filesystem, 0, sizeof( thuwb_platform_filesystem_t ) );
    }

        // UART RX is armed by init_host_port with continuous EasyDMA buffers.
 
//     check_boot_loader();
// 		approtect_hw_disable();
//     // Initialize the async SVCI interface to bootloader before any interrupts are enabled.
// //	err_code = ble_dfu_buttonless_async_svci_init();
// //	APP_ERROR_CHECK(err_code);
// 	log_init();
// 	lfclk_config(); 
// 	app_timers_init();
// 	user_fstorage_init();
//   lfs_init();
//   cmds_init();
// 	clocks_start();
// //	saadc_init();
// 	user_gpio_init(0);
// ////////////////
// //	wdt_init();
// 	rtc_config();
// //	user_timer_config();
// // rand_rgrsp_init_timer( &nrf_timer );
// 	PERFORM_PROTOCOL_SPECIFIED_INIT_TIMER( rand_rgrsp, &nrf_timer );
// 	pwm_common_init();
//   // Enter main loop.
	SPIMx_Init(SPIM1_INSTANCE,NRF_DRV_SPI_FREQ_8M);
// //	SPIMx_Init(SPIM2_INSTANCE,NRF_DRV_SPI_FREQ_8M);
// 	SPIMx_Init(SPIM3_INSTANCE,NRF_SPIM_FREQ_32M);
	init_icm40607_user();
// 	EXTI_Init();
// //	twi_config();
// //	int res = uwbLib_init("authcode", role, "537019000001", DWT_PLEN_128, DWT_BR_6M8, DWT_STS_LEN_256, DWT_PDOA_M3, 0, 0, txbuf, rxbuf);
// 	/////////
// 	power_management_init();
// 	user_ble_init();
	// perform_uwb_reset( (void*)&config );
// //	start_sys_time = dwt_readsystimestamphi32();
// //	uint32 dev_id;
// ////	NRF_LOG_INFO("DEBUG : START SYS_TIME = %lu\r\n%",sys_time);
// //	uint32 i;
// //	for( i = 0; i < 1000; i++ )
// //	{
// ////		volatile uint32 t = dwt_read_reg( SYS_STATUS_ID );
// //		//dwt_setrxtimeout( 0 );
// //		dev_id = dwt_readdevid() + i;
// //	}
// //	end_sys_time = dwt_readsystimestamphi32();
// //	printf( "%d\n\r", end_sys_time );
// //	NRF_LOG_INFO("DEBUG : USED TIME = %lu\r\n%",end_sys_time - start_sys_time);
// //	while( 1 )
// //	{
// //			int64 round = 0x448ec2b2;
// //			int64 reply = 0x448dbb37;
// //			double clkDrift = 1.00000143;
// //			float dist = ( ( ( double )round - ( ( double )reply ) * clkDrift ) - ANALOG_DELAY_TICK * 4. ) / 2 / TICK_PER_MS / 1e3 * C_SPEED;
// ////				
// //			nrf_delay_ms(200);
// //			printf( "%f\r\n", dist );
// //	}
// 	start_ble_tx_run(1000);
//	rand_rg_start( DEV_ID );
//	rand_rgrsp_start( DEV_ID );

	read_uwb_config();
	cmd_load_boot_settings(7);
	uwb_config.aoaOffset=90;  //offset
float matlab_aoa[360] = {
-270.0, -269.0, -268.0, -267.0, -266.0, -265.0, -263.5, -262.8, -262.0, -261.5,
-261.0, -260.0, -258.5, -257.0, -256.0, -254.5, -253.0, -252.0, -251.0, -250.0,
-248.5, -247.0, -246.5, -246.0, -245.0, -244.0, -243.0, -242.0, -241.0, -240.0,
-239.0, -238.0, -237.5, -237.0, -236.0, -235.0, -234.5, -234.0, -233.0, -232.5,
-232.0, -231.5, -231.0, -230.0, -229.0, -228.0, -227.5, -227.0, -226.0, -225.5,
-225.0, -224.0, -222.5, -222.0, -221.5, -221.0, -220.7, -220.3, -220.0, -218.5,
-217.0, -215.5, -214.0, -213.0, -212.0, -210.5, -208.5, -206.5, -204.5, -202.5,
-200.5, -198.0, -195.0, -192.5, -189.5, -186.0, -184.0, -182.5, -181.0, -179.5,
-178.0, -177.0, -176.0, -175.0, -174.5, -174.0, -173.0, -172.0, -171.5, -171.0,
-170.0, -169.5, -169.0, -168.5, -168.0, -167.5, -167.0, -166.5, -166.0, -165.5,
-165.0, -164.5, -164.0, -163.7, -163.3, -163.0, -162.5, -162.0, -161.5, -161.0,
-160.7, -160.3, -160.0, -159.5, -159.0, -158.5, -158.0, -157.5, -157.0, -156.0,
-155.5, -155.0, -154.5, -154.0, -153.5, -153.0, -152.0, -151.5, -151.0, -150.5,
-150.0, -149.0, -148.5, -148.0, -147.0, -146.0, -145.0, -144.0, -143.0, -141.5,
-140.0, -138.5, -137.0, -136.0, -134.5, -133.0, -132.0, -130.5, -129.0, -128.0,
-126.5, -125.0, -123.5, -122.0, -121.0, -120.0, -119.0, -118.0, -117.0, -116.0,
-115.0, -114.0, -113.0, -112.0, -111.0, -110.0, -109.0, -108.0, -106.5, -105.0,
-104.7, -104.3, -104.0, -103.0, -102.0, -101.0, -100.5, -100.0, -99.0, -98.5,
-98.0, -97.0, -96.0, -95.5, -95.0, -94.0, -93.0, -92.5, -92.0, -91.0,
-90.0, -89.0, -88.5, -88.0, -87.0, -86.0, -85.0, -84.0, -83.0, -82.0,
-81.0, -80.0, -78.5, -77.0, -76.0, -75.0, -73.5, -72.0, -71.0, -70.0,
-69.0, -68.0, -66.5, -65.0, -64.0, -63.0, -61.5, -60.0, -59.0, -58.0,
-57.0, -56.0, -55.0, -54.0, -53.0, -51.5, -50.0, -49.0, -48.0, -47.0,
-45.5, -44.0, -42.5, -41.0, -40.0, -38.5, -37.0, -35.5, -34.0, -33.0,
-31.5, -29.5, -28.8, -28.0, -27.7, -27.3, -27.0, -26.0, -25.0, -24.0,
-23.0, -22.5, -22.0, -21.0, -20.5, -20.0, -19.5, -19.0, -18.5, -18.0,
-17.5, -17.0, -16.0, -15.5, -15.0, -14.5, -14.0, -13.5, -13.0, -12.5,
-12.0, -11.5, -11.0, -10.0, -9.5, -9.0, -8.5, -8.0, -7.0, -6.0,
-5.5, -5.0, -4.0, -0.9, 2.2, 3.0, 3.5, 4.5, 10.0, 11.0,
12.0, 13.0, 14.0, 15.0, 16.0, 17.0, 17.8, 18.5, 20.0, 21.0,
22.5, 24.0, 25.0, 26.0, 27.0, 28.0, 29.5, 31.0, 33.0, 33.0,
34.5, 36.0, 38.0, 39.5, 41.5, 43.5, 45.5, 47.5, 49.5, 51.5,
53.0, 54.5, 56.5, 58.0, 59.0, 60.5, 62.0, 63.0, 64.0, 65.0,
66.0, 67.0, 68.0, 68.5, 69.0, 70.0, 71.0, 71.5, 72.0, 73.0,
74.0, 74.5, 75.0, 76.0, 77.0, 77.5, 78.0, 79.0, 80.0, 80.5,
81.0, 82.0, 83.0, 84.0, 85.0, 86.0, 86.5, 87.0, 88.0, 89.0,
};
uwb_config.pdoa1 =-5080;
uwb_config.pdoa2 =-6369;
	for (int k = 0; k<360;k++)
	{
		uwb_config.aoa[k]=matlab_aoa[k];
	}
	
//	static uint8_t text[] = "hello worldddd";
//	static uint8_t text_size = sizeof(text);
//		while (true)
//		{
//			int kk =0;
//			for (kk=0;kk<10000000;kk++)
//			{
//				kk=kk;
//			}
//			//nrf_libuarte_async_tx(&libuarte, text, text_size);	
//			thuwb_platform_host_port.put( text_size,text );
//		}
	
  // double test = 0.;
  // double res = 0.;
  // while( true )
  // {
  //   res = rand_rgrsp_remap_azimuth( test, &uwb_config );
  //   test = ( test >= 180 ) ? -180 : ( test + 10 );
  // }
  
    start_tasks();
    vTaskStartScheduler();
    for (;;) { }
}

void idle_state_handle_user(void)
{
	if(!heartIRQFlag)  //��������ʡ������Ҫ����������������
	{
		idle_state_handle(); 
	}
}
