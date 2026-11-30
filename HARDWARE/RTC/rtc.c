#include "rtc.h"
#include "user_ble_api.h"

#include "timer.h"
#include "exti.h"


#include "gd25qxx.h"
#include "icm426xx_user.h"

#include "adc.h"
#include "wdt.h"
//计数器对应的时间，单位是秒，这里定义的是10秒
#define ANCHOR_TUNNEL_SLOTTIME  164 //32768*0.005s=164 
//定义RTC0的驱动程序实例，0对应RTC0
nrfx_rtc_t rtc_instance_2 = NRFX_RTC_INSTANCE(2);

u16 wdtSecondCnt = 0;
//RTC事件回调函数

static u8 uwbRtcCloseFlag = 1;
static void rtc_handler(nrfx_rtc_int_type_t int_type)
{
	if (int_type == NRFX_RTC_INT_COMPARE0)
	{
		nrfx_rtc_counter_clear(&rtc_instance_2);

	}
}

//配置低频时钟，时钟源设置的是外部32.768KHz晶体
void lfclk_config(void)
{
    //初始化时钟模块，设置低频时钟源
	  ret_code_t err_code = nrf_drv_clock_init();
    APP_ERROR_CHECK(err_code);
    //请求低频时钟，输入参数为NULL表示低频时钟启动后不产生事件
    nrf_drv_clock_lfclk_request(NULL);
}
//配置RTC
void rtc_config(void)
{
    uint32_t err_code;
    
	  //定义RTC初始化配置结构体，并使用默认参数初始化
    nrfx_rtc_config_t config = NRFX_RTC_DEFAULT_CONFIG;
	  //重写分频系数，分频系数设置为4095时的递增频率 = 32768/(4095+1) = 8Hz，即每125ms 计数器递增一次。
	  //TICK事件是在COUNTER计数器递增时发生，所以TICK事件每125ms产生一次
    config.prescaler = 0;
//	config.interrupt_priority = 5;
	  //初始化RTC驱动程序实例的驱动，注册事件句柄
    err_code = nrfx_rtc_init(&rtc_instance_2, &config, rtc_handler);
    APP_ERROR_CHECK(err_code);
    //设置RTC0通道0的比较值：RTC0分频系数设置的是4095，所以计数器递增频率是8，即1秒递增8次
	  //因此，这里COMPARE_COUNTERTIME对应的就是秒
	
}


second_update_t secondUpdate = {0};
u32 secondOfDay = 0;
static void calendar_second_timeout_handler(void * p_context)
{

}


static void imu_sample_timeout_handler(void * p_context)
{
	UNUSED_PARAMETER(p_context);
	imuSampleStatus.sample500msFlag = 1;
}





//void app_timers_init(void)
//{
//	ret_code_t err_code = app_timer_init();
//	APP_ERROR_CHECK(err_code);
//	
//}

u8 bleTxTimerFlag = 0;
void ble_tx_handler(void * p_context)
{
	bleTxTimerFlag = 1;
}
extern u8 bleConectStatus;
void tx_ble_handler(void)
{
	if(bleConectStatus)
		stop_ble_tx_run();
	else
		start_ble_tx_run(1000);
	
	if(bleTxTimerFlag)
	{
		bleTxTimerFlag = 0;
		user_adv_ble();
	}
}

APP_TIMER_DEF(ble_tx_timer);   //ble ????
void app_timers_init(void)
{
	ret_code_t err_code = app_timer_init();
	APP_ERROR_CHECK(err_code);
	err_code = app_timer_create(&ble_tx_timer,  //??????????????
														APP_TIMER_MODE_REPEATED,
														ble_tx_handler);
	APP_ERROR_CHECK(err_code);
}



static u8 bleRtcCloseFlag = 1;
void stop_ble_tx_run(void)
{
	if(!bleRtcCloseFlag)
	{
		uint32_t                err_code;
		err_code = app_timer_stop(ble_tx_timer);
		APP_ERROR_CHECK(err_code);
		bleRtcCloseFlag= 1;
	}
}

void start_ble_tx_run(u32 timeout_ms)
{
	if(bleRtcCloseFlag)
	{
		uint32_t                err_code;
		err_code = app_timer_start(ble_tx_timer, APP_TIMER_TICKS(timeout_ms), NULL);
		APP_ERROR_CHECK(err_code);
		bleRtcCloseFlag= 0;
	}
}
