#include "adc.h"
#include "exti.h"


typedef struct{
	float 	voltage;
	uint8_t battery;
}battery_voltage_type;

u16 g_adc_sample = 0;

battery_voltage_type	battery_arr[]={
	{	4.16,	99  },
	{	4.15,	98  },
	{	4.13,	97  },
	{	4.12,	96  },
	{	4.11,	95  },
	{	4.09,	94  },
	{	4.07,	93  },
	{	4.05,	92  },
	{	4.03,	91  },
	{	4.01,	90  },
	{	4.00,	89  },
	{	3.99,	88  },
	{	3.98,	87  },
	{	3.97,	86  },
	{	3.96,	85  },
	{	3.95,	84  },
	{	3.93,	83  },
	{	3.92,	82  },
	{	3.91,	81  },
	{	3.91,	80  },
	{	3.90,	79  },
	{	3.89,	78  },
	{	3.89,	77  },
	{	3.88,	76  },
	{	3.88,	75  },
	{	3.87,	74  },
	{	3.86,	73  },
	{	3.86,	72  },
	{	3.85,	71  },
	{	3.85,	70  },
	{	3.84,	69  },
	{	3.84,	68  },
	{	3.83,	67  },
	{	3.82,	66  },
	{	3.82,	65  },
	{	3.81,	64  },
	{	3.81,	63  },
	{	3.80,	62  },
	{	3.80,	61  },
	{	3.79,	60  },
	{	3.79,	59  },
	{	3.78,	58  },
	{	3.78,	57  },
	{	3.78,	56  },
	{	3.77,	55  },
	{	3.77,	54  },
	{	3.76,	53  },
	{	3.76,	52  },
	{	3.76,	51  },
	{	3.75,	50  },
	{	3.75,	49  },
	{	3.75,	48  },
	{	3.74,	47  },
	{	3.74,	46  },
	{	3.73,	45  },
	{	3.73,	44  },
	{	3.73,	43  },
	{	3.73,	42  },
	{	3.72,	41  },
	{	3.72,	40  },
	{	3.72,	39  },
	{	3.71,	38  },
	{	3.71,	37  },
	{	3.71,	36  },
	{	3.71,	35  },
	{	3.70,	34  },
	{	3.70,	33  },
	{	3.70,	32  },
	{	3.70,	31  },
	{	3.70,	30  },
	{	3.69,	29  },
	{	3.69,	28  },
	{	3.69,	27  },
	{	3.68,	26  },
	{	3.68,	25  },
	{	3.68,	24  },
	{	3.67,	23  },
	{	3.67,	22  },
	{	3.67,	21  },
	{	3.66,	20  },
	{	3.66,	19  },
	{	3.65,	18  },
	{	3.65,	17  },
	{	3.64,	16  },
	{	3.64,	15  },
	{	3.63,	14  },
	{	3.63,	13  },
	{	3.63,	12  },
	{	3.62,	11  },
	{	3.62,	10  },
	{	3.61,	9   },
	{	3.60,	8   },
	{	3.60,	7   },
	{	3.58,	6   },
	{	3.57,	5   },
	{	3.55,	4   },
	{	3.52,	3   },
	{	3.48,	2   },
	{	3.44,	1   },
	{	3.40,	0   }
};


#define ADC_BUF_MAX	66
uint16_t adc_buf[66];
uint8_t adc_index = 0;


static void battery_charge_detect(float  battery_voltage);
//SAADC事件回调函数，只有一个缓存填满后才会进入事件回调函数
void saadc_callback(nrfx_saadc_evt_t const * p_event)
{
	
}


//初始化SAADC，配置使用的SAADC通道的参数和缓存
void saadc_init(void)
{
	uint16_t tmp;
	uint8_t i;
    ret_code_t err_code;
	//定义ADC通道配置结构体，并使用单端采样配置宏初始化，
	//NRF_SAADC_INPUT_AIN2是使用的模拟输入通道
    nrf_saadc_channel_config_t channel_config =
    NRFX_SAADC_DEFAULT_CHANNEL_CONFIG_SE(NRF_SAADC_INPUT_AIN4);
    //初始化SAADC，注册事件回调函数。
	  err_code = nrf_drv_saadc_init(NULL, saadc_callback);
    APP_ERROR_CHECK(err_code);
    //初始化SAADC通道0
    err_code = nrfx_saadc_channel_init(4, &channel_config);
    APP_ERROR_CHECK(err_code);
	
}


uint16_t get_adc(uint8_t fist_flag)
{
	uint32_t adc_sum_val = 0;
	uint16_t temp_saadc_val = 0,adc_max = 0,adc_min = 0xffff;
	uint8_t i=0;
	nrfx_saadc_sample_convert(0,&temp_saadc_val);
	
	if(++adc_index >= ADC_BUF_MAX){
		adc_index = 0;
	}
	
	for(i=0;i<ADC_BUF_MAX;i++){
		if(adc_max < adc_buf[i]){
			adc_max = adc_buf[i];
		}
		if(adc_min > adc_buf[i]){
			adc_min = adc_buf[i];
		}
		adc_sum_val += adc_buf[i];
	}
	
	adc_sum_val -= adc_max;
	adc_sum_val -= adc_min;
	return adc_sum_val/(ADC_BUF_MAX-2);
}









