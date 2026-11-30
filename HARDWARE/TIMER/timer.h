#ifndef __TIMER_H
#define __TIMER_H
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include "nrf_delay.h"
#include "boards.h"
#include "nrf_drv_clock.h"
#include "sys.h"
#include "uwbLib.h"
#include "exti.h"
#include "nrf_drv_timer.h"

void user_timer_config(void);
void uwb_rx_timer_start(void);
void reload_time1_cc_channel1(uint32_t time_us);
void reload_time1_cc_channel0(uint32_t time_us);
void clocks_start(void);
void pwm_common_init(void);
void pwm_play(void);
void stop_pwm_play(void);
#endif


