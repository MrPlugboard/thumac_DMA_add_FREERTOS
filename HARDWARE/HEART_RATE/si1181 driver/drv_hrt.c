#include "drv_hrt.h"
#include "si117x_functions.h"
#include "si117x_config.h"
#include "exti.h"
#include "ms5837.h"
#include "user_ble_api.h"
#include "icm426xx_user.h"
#include "drv_hrt.h"
#include "nrf_uart.h"
#include "uart.h"
#ifdef OHRLIB_PRESENT	
#include "Ohrdriver.h"
#endif


#define MOUDLE_INFO_ENABLED 							0
#define MOUDLE_DEBUG_ENABLED   					  0
#define MOUDLE_NAME                     "[DRV_HRT]:"

#if MOUDLE_INFO_ENABLED == 1
#define INFO_PRINTF(...)                  RTT_LOG_PRINTF(__VA_ARGS__)     
#define INFO_HEXDUMP(p_data, len)         RTT_LOG_HEX_DUMP(p_data, len)        
#else
#define INFO_PRINTF(...) 
#define INFO_HEXDUMP(p_data, len)             
#endif

#if MOUDLE_DEBUG_ENABLED == 1
#define DEBUG_PRINTF(...)                  RTT_LOG_PRINTF(__VA_ARGS__)      
#define DEBUG_HEXDUMP(p_data, len)        RTT_LOG_HEX_DUMP(p_data, len)      
#else
#define DEBUG_PRINTF(...)   
#define DEBUG_HEXDUMP(p_data, len) 
#endif


#define OHRLOG

static drv_hrt_callback m_callback;


static void drv_hrt_irq_init(void);
#ifdef OHRLOG
 uint8_t ohrlogbuff[32*20+1];
#endif
void drv_hrt_init(drv_hrt_callback callback)
{
	m_callback = callback;
	
//	am_hal_gpio_pin_config(GPIO_PIN_NUM_HRT_5V_ENABLE, AM_HAL_GPIO_OUTPUT);
//	am_hal_gpio_out_bit_clear(GPIO_PIN_NUM_HRT_5V_ENABLE);
//	am_hal_gpio_pin_config(GPIO_PIN_NUM_HRT_3V3_ENABLE, AM_HAL_GPIO_OUTPUT);
//	am_hal_gpio_out_bit_clear(GPIO_PIN_NUM_HRT_3V3_ENABLE);	
	
	drv_hrt_all_auto_test();
	
	drv_hrt_irq_init();	
	
}
//uint8_t tab_encrypt[50];
#define tab_encrypt 0xF1000
void drv_hrt_enable(uint32_t currentTemp,uint8_t cfgTemp,uint8_t powerOnInit)
{
	uint8_t error = 0;
	int16_t ret = 0;

//	if(!powerOnInit)
		drv_hrt_suspend();
	nrf_delay_ms(50);
	error = OHRL_init((uint32_t *)tab_encrypt , currentTemp, cfgTemp, ohrlogbuff);  //test PPG SNR
	
	Initial_Pedometer(1,1);
	OHRL_logStep(0);
	if(powerOnInit)
	{
		u8 * icID;
		icID = (u8 *)0x10000060;
		for(u8 i=0; i < 8;i++)
			printf("%02x",icID[i]);
		printf("\r\n");
		if(OHRL_ENCRYPT_CHECK_PASS != error)
		{
			Si117x_Stop();
			uart_printf("OHRL_KEY ERROR\r\n");
			return;
		}
		Si117xReset(); //重启心率传感?
		nrf_delay_ms(20);
	}

	ret = Si117x_Start(OHRL_getPPGmode(),OHRL_GetLEDcurrent_Total());

	if(ret ==0) 
	{ 
		//启动成功
		drv_hrt_irq_enable();
		drv_hrt_5v_enable();//打开LED电源， 启动成功后再打开LED电源！
		tag_status.HEART_RATE = 1;
		if(powerOnInit)uart_printf("OHRL OK\r\n");
	} 
	else
	{ 
		//启动失败 
		tag_status.HEART_RATE = 0;
		if(powerOnInit)uart_printf("OHRL_HARDWARE ERROR\r\n");
	}
}


void drv_hrt_5v_enable(void)
{
	HEART_5V_ON;
}

void drv_hrt_5v_disable(void)
{
	HEART_5V_OFF;
}
void drv_hrt_3v3_enable(void)
{
//	am_hal_gpio_out_bit_set(GPIO_PIN_NUM_HRT_3V3_ENABLE);

}

void drv_hrt_3v3_disable(void)
{
//	am_hal_gpio_out_bit_clear(GPIO_PIN_NUM_HRT_3V3_ENABLE);

}

void drv_hrt_suspend(void)
{
	Si117x_Stop();
	drv_hrt_5v_disable();
}



#ifdef OHRLOG
static void sendData(uint8_t *data, uint8_t len)
{
	
	uint8_t chksum = len,i;
	uint8_t sdata;
	uint8_t temp[50];

	temp[0] = 0xFC;
	temp[1] =  len;
	
	for(i=0;i<len;i++)
	{
		sdata = *data++;
		temp[2+i] = sdata;
		chksum += sdata;
	}
	temp[2+len] = (~chksum+1);
	ble_or_uart_printf(temp, len+3);
//	drv_nrf52_send((uint8_t *)temp, len+3);
}
uint32_t counts_ppgint = 0;
uint32_t counts_ppgint2 = 0;
static uint8_t index = 0;
static uint8_t Log_sendout(uint8_t * logbuf)
{	
	u8 sendBufferHex[300] ={0},lengthB = 0;
	if(index!=logbuf[0])
	{
		for(uint8_t i = 0; i < 20; i++)
		lengthB += sprintf(&sendBufferHex[lengthB],"%02x",logbuf[i+index*20+1]);
		lengthB += sprintf(&sendBufferHex[lengthB],"\r\n");
		ble_or_uart_printf(sendBufferHex, lengthB);
//	   sendData(&logbuf[index*20+1], 20); //send raw data to nrf52
		 ++counts_ppgint2;
		 if(++index==32)
		 {
			index=0;
		 }
		 return 1;
	}
	return(0);
}	
#endif

u8 spo2MotionFlag; //血氧运动检测
u8 testHeartRateMode = 0;
void drv_hrt_int_handler(void)
{
	static u8 enterTestHeartFlag =0,immediateInitHrt = 1; //脱腕状态下，立即初始化一次
	type_SPO2_output SPO2_output = {0};

//	Log_sendout(ohrlogbuff);	
	if(heartIRQFlag)//现在的采集频率为4Hz
		heartIRQFlag = 0;
	else
		return ;
	if(testHeartRateMode == 1) //测试心率血氧模式
	{
		user_uart_config(NRF_UART_BAUDRATE_115200);
		drv_hrt_enable(0x333319, 0xFF,0);
		testHeartRateMode = 0;
		enterTestHeartFlag = 1;
	}
	//////////////////////////
	HeartRateMonitor_interrupt_handle();	
	if(spo2MeasureFlag)get_spo2output(&SPO2_output);
	if(OHRL_data.heartrate != 0)
		sensorData.heartRateNow = OHRL_data.heartrate;
	////////////////////
	#define WRISE_OFF_TIMEOUT 60*4 //脱腕超过一分钟，重新初始化
	static u16 offwrisetCnt = 0; //第一次直接
	if(spo2MeasureFlag)		//	if(SPO2_output.spo2_average > 90 && SPO2_output.spo2_average < 100 )
		sensorData.spo2Now = SPO2_output.spo2_average;
	if(OHRL_data.onwrist != 0)//脱腕就把心率血氧设为0
	{
		sensorData.heartRateNow = 0;
		sensorData.spo2Now = 0;
		if(spo2MeasureFlag)
			spo2MotionFlag = 1; //如果脱腕状态下做血氧检测，测中断检测
		if(offwrisetCnt++ == WRISE_OFF_TIMEOUT || immediateInitHrt) //脱腕超过一分钟，重新初始化
		{
			offwrisetCnt= 0;
			immediateInitHrt = 0;
			drv_hrt_enable(0,0,0); //重新初始化为心率模式
		}
	}
	else
	{
		offwrisetCnt = 0;
	}
	
	/////////////////////////////
	
	if(PedoSummary.handup_Disp_flg==1) 
	{		
		PedoSummary.handdown_check_timer = SAMPLERATE_PEDO * 5; // max 5 seconds display on time
		PedoSummary.handup_Disp_flg = 0;
		//LCD_BL_ON;
	}
	else if(PedoSummary.handup_Disp_flg==2)
	{
		PedoSummary.handup_Disp_flg = 0;
		//LCD_BL_OFF;
	}
	//////////////
	static u8 spo2MeasureLast = 0;
	if(spo2MeasureLast != spo2MeasureFlag) //切换工种模式
	{
		u8 setHeartWorkMode;
		spo2MeasureLast = spo2MeasureFlag;
		if(spo2MeasureFlag == 0)setHeartWorkMode = 0;
		else setHeartWorkMode = 2;

		drv_hrt_enable(0,setHeartWorkMode,0);
	}
	////////////
	sensorData.stepCount = PedoSummary.TotalSteps_ul;
	////////////采集地磁数据 一秒四次
	//OHRL output
	//IMU input
//	Log_sendout(ohrlogbuff);

//	u8 magnetDataLength,strble[70];
//	magnetDataLength = sprintf((char *)strble, "heartRate:%d spo2:%d ppg_g:%d wrist_ir%d onwrist:%d\r\n",
//	 								  OHRL_data.heartrate,SPO2_output.spo2_average, OHRL_data.ppg_g,OHRL_data.wrist_ir, OHRL_data.onwrist);
//	 ble_or_uart_printf(strble, magnetDataLength);
	
	if(enterTestHeartFlag)
	{
		u8 magnetDataLength,strble[70];
		magnetDataLength = sprintf((char *)strble, "ppg_g:%d spo2_ir:%d spo2_r:%d snr_ir:%d snr_r:%d snr_g:%d\r\n",
										  OHRL_data.ppg_g,OHRL_data.spo2_ir,OHRL_data.spo2_r,OHRL_data.snr_ir,OHRL_data.snr_r,OHRL_data.snr_g);
		ble_or_uart_printf(strble, magnetDataLength);
		
		if((OHRL_data.ppg_g >= 8000) && (OHRL_data.ppg_g <= 15000) && (OHRL_data.spo2_ir >= 8000) && (OHRL_data.spo2_ir <= 15000)
		 &&(OHRL_data.spo2_r >= 8000) && (OHRL_data.spo2_r <= 15000) 
		 &&(OHRL_data.snr_g >= 83) && (OHRL_data.snr_ir >= 83) && (OHRL_data.snr_r >= 83))
		{
			magnetDataLength = sprintf((char *)strble, "SNR OK\r\n");
			ble_or_uart_printf(strble, magnetDataLength);
		}
		magnetDataLength = sprintf((char *)strble, "acc_x:%0.3f acc_y:%0.3f acc_z:%0.3f gyro_x:%0.3f gyro_y:%0.3f gyro_z:%0.3f\r\n",
										  imu9AxisData[0].raw_acc_xyz[0]/4096.0,imu9AxisData[0].raw_acc_xyz[1]/4096.0,imu9AxisData[0].raw_acc_xyz[2]/4096.0,
										  imu9AxisData[0].raw_gyro_xyz[0]/32.768,imu9AxisData[0].raw_gyro_xyz[1]/32.768,imu9AxisData[0].raw_gyro_xyz[2]/32.768);
		ble_or_uart_printf(strble, magnetDataLength);
		static u8 ms5832SampleCnt =0;
		if(ms5832SampleCnt++ > 4)
		{
			float temperature;
			temperature = MS5837ReadData();
			magnetDataLength = sprintf((char *)strble, "AirPressure:%d temperature:%0.1f\r\n", sensorData.AirPressure,temperature);
			ble_or_uart_printf(strble, magnetDataLength);
			ms5832SampleCnt = 0;
		}
		
		
	}
}


static void hrt_int_handle(void)
{
	//DEBUG_PRINTF(MOUDLE_NAME"hrt_int_handle\r\n");
	if(m_callback)
		m_callback(HRT_EVT_PPG_INTERRUPT, true, NULL, 0);
}
static void drv_hrt_irq_init(void)
{
//	am_hal_gpio_int_register(GPIO_PIN_NUM_HRT_INT, hrt_int_handle);
//	am_hal_gpio_pin_config(GPIO_PIN_NUM_HRT_INT,AM_HAL_GPIO_INPUT|AM_HAL_GPIO_PULLUP);
//	am_hal_gpio_int_polarity_bit_set(GPIO_PIN_NUM_HRT_INT,AM_HAL_GPIO_FALLING);
//	am_hal_gpio_int_clear(AM_HAL_GPIO_BIT(GPIO_PIN_NUM_HRT_INT));

}


void drv_hrt_irq_disable(void)
{
	nrf_drv_gpiote_in_event_disable(HEART_INT_PIN);  

}
void drv_hrt_irq_enable(void)
{
	nrf_drv_gpiote_in_event_enable(HEART_INT_PIN,true);  
}


uint32_t drv_hrt_all_auto_test(void)
{
	uint32_t error = 0;
	drv_hrt_3v3_enable();
	nrf_delay_ms(50);	
	//drv_i2c_hw1_enable();
	int16_t ret = Si117x_checkstart();
	if(ret != 0)
	{
		error = 1;
	}	
	//drv_i2c_hw1_disable();		
	drv_hrt_3v3_disable();
	
	return error;
}
	
void si117x_init(void)
{
	bool spo2_enable = true;
	bool ppg_daily = false;

	drv_hrt_enable(0,0,1); //2 0
}
