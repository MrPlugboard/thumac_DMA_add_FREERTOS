#ifndef __RTC_H
#define __RTC_H
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include "nrf_delay.h"
#include "boards.h"
#include "nrf_drv_rtc.h"
#include "nrf_drv_clock.h"
#include "sys.h"
#include "uwbLib.h"
#include "app_timer.h"
#include "nrf_drv_timer.h"

#define RTC_US_UNIT 30.517578125
#define SAVE_DATA_NUMBER 50
void lfclk_config(void);
void rtc_config(void);

void app_timers_init(void);
void uwb_rx_timer_start(void);
void uwb_rx_timer_stop(void);

void app_calendar_second_timer_start(u32 timeout_ms);
void app_sound_play_timer_stop(void);
void app_alarm_play_timer_stop(void);
void app_alarm_play_timer_start(u32 timeout_ticks);
void app_power_alarm_start(u32 timeout_ms);

void user_timer_config(void);

void clear_rtc2_cnt(void);
void app_universal_timer_stop(void);
void reload_rtc2_cc0(u32 cc_value); //иж????бу??????rtc2 cc0??????
u32 convert_systime_rtctime(u32 systime);
void load_calibration_system_time(u32 systime); // ???????????????иж??
void imu_data_write_handler(void);

void app_imu_sample_timer_stop(void);
void gui_user_timer_start(u32 timeout_ms);
void app_key_timer_start(u32 timeout_ms);
void app_key_timer_stop(void);
uint32_t measureRunTime(u8 startFlag);
void app_key_timer_start(u32 timeout_ms);
void app_key_timer_stop(void);
void start_uwb_period_run(void);
void stop_uwb_period_run(void);
void gui_user_timer_stop(void);
void control_buzzer_mot(u16 motDuration, u16 buzzerDuration,u8 playMode);
void nfc_scan_timer_start(u32 timeout_ms);
void nfc_scan_timer_stop(void);

extern u16 wdtSecondCnt;
extern u8 nfc_scan_flag;

typedef struct{
unsigned char    imuWaitRestCnt;
unsigned char    measureBatteryCnt;
unsigned char    guiUpdateCnt;
} second_update_t;
extern u32 secondOfDay;
extern second_update_t secondUpdate;

extern void stop_ble_tx_run(void);
extern void start_ble_tx_run(u32 timeout_ms);
extern u8 bleTxTimerFlag;
extern void tx_ble_handler(void);
#endif



