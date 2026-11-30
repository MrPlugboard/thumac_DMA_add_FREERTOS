#ifndef _ADC_H
#define _ADC_H
#include "nrf_drv_saadc.h"
#include "sys.h" 
#include "nrf_delay.h"
#define VOLT_ALARM_THRESHOLD 7  //电池电压报警阈值
#define VOLT_SHUTDOWN_THRESHOLD 0 //电池电压关闭阈值
#define VOLT_POSTIME  600 //10分钟采集一次
//#define CONTINUE_ALARM_TIME 3
#define AD_SAMPLE_CNT   5
void saadc_init(void);
void battery_voltage_sample(u16 second);


extern uint8_t adc_sample_flg;
extern uint16_t get_adc(uint8_t fist_flag);
extern void battery_voltage_pro(uint8_t fist_flag);
#endif
