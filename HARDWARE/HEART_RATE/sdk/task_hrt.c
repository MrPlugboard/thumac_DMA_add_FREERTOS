#include "task_hrt.h"
#include "rtt_log.h"
#include "drv_hrt.h"
#include "task_step.h"
#include "dev_acc_gyro.h"
#include "board.h"

#include "am_mcu_apollo.h"
#include "am_util_delay.h"

#include "si117x_config.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "portmacro.h"
#include "portable.h"
#include "event_groups.h"

#include "Ohrdriver.h"

static uint32_t time1sec = 0;
static TimerHandle_t m_timer = NULL;
static uint8_t m_timer_evt = 0;
uint16_t ppg_int_failtimes = 0;
#define MOUDLE_INFO_ENABLED 							1
#define MOUDLE_DEBUG_ENABLED   					  1
#define MOUDLE_NAME                     "[TASK_HRT]:"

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

#define TASK_HRT_PRIORITY            5

static void task_ohr_timer_start(uint32_t timeout_msec, bool is_isr);
static void task_ohr_timer_stop(bool is_isr);


static TaskHandle_t task_handle = NULL;
static uint32_t m_evt = 0;
static uint8_t m_buffer[256];
static uint32_t m_buffer_len = 0;

void task_hrt_handler(uint32_t evt, bool is_isr, uint8_t *p_data, uint32_t len)
{
	if(evt == HRT_EVT_HRT_DISABLE)//立刻关闭心率中断，中断不再打断关闭功能
		drv_hrt_irq_disable();
	
    m_evt = evt;
		m_buffer_len = 0;
		if(p_data != NULL && len != 0)
		{
			memset(m_buffer,0,sizeof(m_buffer));
			memcpy(m_buffer,p_data, len);
			m_buffer_len = len;		
		}	
    if (is_isr) {
    		BaseType_t yield_req = pdFALSE;
    		vTaskNotifyGiveFromISR(task_handle, &yield_req);
    		portYIELD_FROM_ISR(yield_req);	
    }
    else {
        xTaskNotifyGive( task_handle );
    }	  

}


static void task( void *pvParameters )
{	
	static uint8_t hr_int = 0;
	static uint8_t hr_4hz = 0;
	drv_hrt_init(task_hrt_handler);
	dev_acc_init();
	vTaskDelay(2000);
	task_hrt_handler(HRT_EVT_HRT_ENABLE, false, NULL, 0);
	static uint16_t wristoff_timer = 0;
	while(1)
	{
		
		(void) ulTaskNotifyTake(pdTRUE,portMAX_DELAY); 
		 {
				switch(m_evt)
				{
					case HRT_EVT_TIMER_INTERRUPT:
						//++time1sec;
						if(PedoSummary.PedoSleep_flag==1 && OHRL_data.onwrist>0)
						{
							    //此处可以讲gsensor休眠了，唤醒的时候再执行 drv_hrt_restart();	

									StepAccFifoData.datalen = 2*dev_acc_get_fifo_data(StepAccFifoData.data.words);
									OHRL_pushXYZ(&StepAccFifoData);
									OHRL_algorithm();
									if(PedoSummary.PedoSleep_flag == 0)//gsensor 唤醒
									{
											drv_hrt_restart();	//重启心率传感器		
											if(wristoff_timer>60)
											{
												OHRL_reset();//脱腕超过1分钟，重启算法
												DEBUG_PRINTF("RESET OHRL!!!!!!!!!!!!!!!!!!\r\n");//
											}
									}
						}
						else
						if(hr_int ==0 )
						{
								drv_hrt_int_handler();
						}
						hr_int = 0;
						break;
					case HRT_EVT_PPG_INTERRUPT:{
						
						hr_int = 2;
						//if(time1sec%11 ==0)hr_int = 0;
						if(OHRL_data.onwrist==0)wristoff_timer = 0;
						drv_hrt_int_handler();
						if(OHRL_data.onwrist>0)
						{
								if(PedoSummary.PedoSleep_flag==1)
								{
									drv_hrt_suspend();//脱腕后，且静止状态，停止ppg传感器					
								}									
						}
						
					}break;   			
					case HRT_EVT_HRT_ENABLE:{
						DEBUG_PRINTF(MOUDLE_NAME"HRT_EVT_HRT_ENABLE\r\n");
						task_ohr_timer_start(250, NULL);
						dev_acc_pwron();
						drv_hrt_enable();
					}break; 			
					case HRT_EVT_HRT_DISABLE:{
						DEBUG_PRINTF(MOUDLE_NAME"HRT_EVT_HRT_DISABLE\r\n");
						drv_hrt_disable();
						dev_acc_pwroff();
						task_ohr_timer_stop(NULL);
					}break; 		
				}				
		 
		 }			 
	
	}
	
}

void task_ohrcounter_handler(uint32_t evt, bool is_isr, uint8_t *p_data, uint32_t len)
{
    m_evt = evt;
		m_buffer_len = 0;
		if(p_data != NULL && len != 0)
		{
			memset(m_buffer,0,sizeof(m_buffer));
			memcpy(m_buffer,p_data, len);
			m_buffer_len = len;		
		}	
    if (is_isr) {
    		
    		BaseType_t yield_req = pdFALSE;
    		vTaskNotifyGiveFromISR(task_handle, &yield_req);
    		portYIELD_FROM_ISR(yield_req);	
    }
    else {
        xTaskNotifyGive( task_handle );
    }	    
}

static void timer_callback(TimerHandle_t xTimer)
{
//	INFO_PRINTF(MOUDLE_NAME"timer_callback\r\n");
	task_ohrcounter_handler(HRT_EVT_TIMER_INTERRUPT, false, NULL, 0);
}

void task_ohr_timer_start(uint32_t timeout_msec, bool is_isr)
{
	if(is_isr) {
		BaseType_t xHigherPriorityTaskWoken = pdFALSE;
		if( xTimerChangePeriodFromISR( m_timer,  timeout_msec / portTICK_PERIOD_MS ,&xHigherPriorityTaskWoken ) != pdPASS )
		{
//			ERROR_HANDLER(ERROR_NO_MEM);
		}
		if( xHigherPriorityTaskWoken != pdFALSE )
		{
			portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
		}	
	} else {
	
		if( xTimerChangePeriod( m_timer, timeout_msec / portTICK_PERIOD_MS, 100 ) != pdPASS )
		{
//			ERROR_HANDLER(ERROR_NO_MEM);
		}
	}
}

void task_ohr_timer_stop(bool is_isr)
{
	if(is_isr)
	{
		BaseType_t xHigherPriorityTaskWoken = pdFALSE;
		if( xTimerStopFromISR( m_timer, &xHigherPriorityTaskWoken ) != pdPASS )
		{
//			ERROR_HANDLER(ERROR_NO_MEM);
		}
		if( xHigherPriorityTaskWoken != pdFALSE )
		{
			portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
		}	
	}
	else{
	
		if (pdPASS != xTimerStop(m_timer, 100))
		{	
//			ERROR_HANDLER(ERROR_NO_MEM);
		}
	}	

}


void task_hrt_init(void)
{
	BaseType_t ret = xTaskCreate(task, "hrt", 1024, 0, TASK_HRT_PRIORITY, &task_handle);
	if(ret != pdPASS || task_handle == NULL)
	{

	}
	m_timer = xTimerCreate("ohr",
						 ( 1000 / portTICK_PERIOD_MS ),
						 pdTRUE,
						 NULL,
						 timer_callback);
	if (NULL == m_timer)
	{
//		ERROR_HANDLER(ERROR_NO_MEM);
	}
	

}





































