#include "timer.h"
#include "nrf_drv_pwm.h"
//定义Timer0的驱动程序实例。驱动程序实例的ID对应Timer的ID，如NRF_DRV_TIMER_INSTANCE(0)对应Timer0
const nrfx_timer_t TIMER2_TIMEOUT = NRFX_TIMER_INSTANCE(2);
const nrfx_timer_t TIMER1_TIMEOUT = NRFX_TIMER_INSTANCE(1);



extern u8 battery_level_tag;
extern u16 TAG_SN_16bit;

extern u8 SPITimeOutFlag;

void timer1_led_event_handler(nrf_timer_event_t event_type, void* p_context)
{
    switch (event_type)
    {
		//因为我们配置的是使用CC通道0，所以事件回调函数中判断NRF_TIMER_EVENT_COMPARE0事件
		case NRF_TIMER_EVENT_COMPARE0:
		{
		}
		break;

		default:
		//Do nothing.
		break;
    }
}


void timer2_event_handler(nrf_timer_event_t event_type, void* p_context)
{
    switch (event_type)
    {
        //因为我们配置的是使用CC通道0，所以事件回调函数中判断NRF_TIMER_EVENT_COMPARE0事件
			  case NRF_TIMER_EVENT_COMPARE0:
				
            break;

        default:
            //Do nothing.
            break;
    }
}

//启动64MHz时钟（外部32MHz晶体），无线通讯必须使用外部晶体，否则精度不够
void clocks_start(void)
{
    NRF_CLOCK->EVENTS_HFCLKSTARTED = 0;//清零高频时钟启动事件
    NRF_CLOCK->TASKS_HFCLKSTART = 1;   //启动高频时钟
    //等待高频时钟启动完成
    while (NRF_CLOCK->EVENTS_HFCLKSTARTED == 0);
}



void user_timer_config(void)
{
	  uint32_t err_code = NRF_SUCCESS;
	  //定时时间2ms
	  uint32_t time2_us = 125; //5
	  //保存定时时间对应的Ticks
    uint32_t time2_ticks;
	
	  //定义定时器配置结构体，并使用默认配置参数初始化结构体
    nrfx_timer_config_t timer_cfg = NRFX_TIMER_DEFAULT_CONFIG;

	err_code = nrfx_timer_init(&TIMER1_TIMEOUT, &timer_cfg, timer1_led_event_handler);
	APP_ERROR_CHECK(err_code);

	
}




void uwb_rx_timer_start(void)
{
//	nrfx_timer_clear(&TIMER1_TIMEOUT);
//	nrfx_timer_resume(&TIMER1_TIMEOUT);
	nrfx_timer_enable(&TIMER1_TIMEOUT);  //开始计时 2ms
}

static nrfx_pwm_t m_pwm0 = NRFX_PWM_INSTANCE(0);
void pwm_common_init(void)
{
    nrfx_pwm_config_t const config0 =
    {
        .output_pins =
        {
            BUZZER_PIN, //通道0映射到P0.17（驱动开发板上的指示灯D1），空闲状态输出高电平
            NRFX_PWM_PIN_NOT_USED, //通道1映射到P0.18（驱动开发板上的指示灯D2），空闲状态输出高电平
            NRFX_PWM_PIN_NOT_USED, //通道2映射到P0.19（驱动开发板上的指示灯D3），空闲状态输出高电平
            NRFX_PWM_PIN_NOT_USED              //通道3不使用
        },
        .irq_priority = APP_IRQ_PRIORITY_LOWEST,//中断优先级
        .base_clock   = NRF_PWM_CLK_1MHz,       //PWM时钟频率设置为1MHz  
        .count_mode   = NRF_PWM_MODE_UP,        //向上计数模式
        .top_value    = 250,                  //计数最大值为10000
        .load_mode    = NRF_PWM_LOAD_COMMON,    //通用装载模式
        .step_mode    = NRF_PWM_STEP_AUTO       //序列中的周期自动推进
    };
		//初始化PWM
    APP_ERROR_CHECK(nrfx_pwm_init(&m_pwm0, &config0, NULL));
//	pwm_play();
}

//播放PWM
static nrf_pwm_values_common_t seq0_valuesS[2] = {125,125};
void pwm_play(void)
{
    //定义PWM播放序列，播放序列包含了PWM序列的起始地址、大小和序列播放控制描述
	  nrf_pwm_sequence_t const seq0 =
    {
        .values.p_common = seq0_valuesS,//指向PWM序列
        .length          = NRF_PWM_VALUES_LENGTH(seq0_valuesS),//PWM序列中包含的周期个数
        .repeats         = 0, //序列中周期重复次数为0
        .end_delay       = 0  //序列后不插入延时
    };
    //启动PWM序列播放，flags设置为NRFX_PWM_FLAG_LOOP：序列播放完成后，自动触发任务重新播放
		//如改为NRFX_PWM_FLAG_STOP，则播放结束后，PWM停止
    (void)nrfx_pwm_simple_playback(&m_pwm0, &seq0, 1,
                                       NRFX_PWM_FLAG_LOOP);
}

void stop_pwm_play(void)
{
	nrfx_pwm_stop(&m_pwm0,1);
	nrf_gpio_pin_clear(BUZZER_PIN);
}