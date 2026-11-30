/*
 *
 * ����������	
 *
 * ��ǰ�汾��1.0
 *
 * �������ߣ�
 * �������ڣ�
 *
 * �޸��ߣ�
 * �޸�ʱ�䣺
 * �޸�ԭ��
 */

#include "port.h"
#include "deca_device_api.h"
#include "exti.h"

#include "sdk_config.h"
#include "SoundPlay.h"

#include "nrf_drv_spi.h"
#include "spi.h"
#include "nrf_drv_gpiote.h"
#include "boards.h"
#include "uwbLib.h"
#include "adc.h"
#include "nrfx_wdt.h"
#include "user_ble_api.h"
#include "icm426xx_user.h"
#include "ms5837.h"

#include "drv_hrt.h"
#include "wdt.h"

#include "si117x_functions.h"
#include "si117x_config.h"
#define  TX_delay_ms  4

sensorData_t sensorData = {0};
tag_status_t tag_status = {0};

nrfx_rtc_t rtc1;

extern u16 static_status_cnt;
u8 heartIRQFlag = 0;
static void report_worke_confirmID(u16 reportPeriodSecond);
static void check_external_device_status(u8 checkTimeMinute);

void in_pin_handler_port(nrf_drv_gpiote_pin_t pin, nrf_gpiote_polarity_t action)
{

	if(pin == HEART_INT_PIN)
	{
		heartIRQFlag = 1;
	}
	
}



void in_pin_handler(nrf_drv_gpiote_pin_t pin, nrf_gpiote_polarity_t action)
{
	if(pin == DWM_IRQ_PIN)
    {
		do
	 {
//				decamutexon();
        uwbLib_callback();
     }
		while(nrf_gpio_pin_read(DWM_IRQ_PIN) == 1); //while IRS line active (ARM can only do edge sensitive interrupts)
    }
}



void boot_up(void) //����
{
	NVIC_SystemReset();  //ֱ������ϵͳ
}



//�ⲿ�жϳ�ʼ��
void EXTI_Init(void)
{
	ret_code_t err_code;		
	//��ʼ��GPIOTE����ģ��
	printf("init exti\r\n");
	err_code = nrf_drv_gpiote_init();
	APP_ERROR_CHECK(err_code);
	//���´�������P0.13��ΪGPIOTE���룬���ֱ��������������ء��½��غ������ƽ�仯�����¼�
	//�ߵ�ƽ���͵�ƽ�仯�����¼������½��ز����¼�
	nrf_drv_gpiote_in_config_t in_config1 = GPIOTE_CONFIG_IN_SENSE_LOTOHI(true);

	in_config1.pull = NRF_GPIO_PIN_PULLDOWN;
	//���ø�����ΪGPIOTE����
	err_code = nrf_drv_gpiote_in_init(DWM_IRQ_PIN, &in_config1, in_pin_handler);
	APP_ERROR_CHECK(err_code);

//	nrf_drv_gpiote_in_config_t in_config4 = GPIOTE_CONFIG_IN_SENSE_HITOLO(true);
	//���ø�����ΪGPIOTE����
//	in_config4.pull = NRF_GPIO_PIN_PULLUP;
//	err_code = nrf_drv_gpiote_in_init(HEART_INT_PIN, &in_config4, in_pin_handler_port);
//	APP_ERROR_CHECK(err_code);
//	
//	nrf_drv_gpiote_in_config_t in_config_sos = GPIOTE_CONFIG_IN_SENSE_HITOLO(true);
//	err_code = nrf_drv_gpiote_in_init(KEY_BACK, &in_config_sos, in_pin_handler_port);
//	APP_ERROR_CHECK(err_code);

//	
//	nrf_drv_gpiote_in_config_t in_config_key_down = GPIOTE_CONFIG_IN_SENSE_HITOLO(true);
//	err_code = nrf_drv_gpiote_in_init(KEY_NEXT, &in_config_key_down, in_pin_handler_port);
//	APP_ERROR_CHECK(err_code);

//	
//	nrf_drv_gpiote_in_config_t in_config_key_firm = GPIOTE_CONFIG_IN_SENSE_HITOLO(true);
//	err_code = nrf_drv_gpiote_in_init(KEY_CONFIRM, &in_config_key_firm, in_pin_handler_port);
//	APP_ERROR_CHECK(err_code);

	
//	nrf_gpio_cfg_input(CHARGE_IN_PIN,NRF_GPIO_PIN_NOPULL);
//	nrf_gpio_cfg_input(STAT1_IN_PIN,NRF_GPIO_PIN_NOPULL);
	
	nrf_drv_gpiote_in_event_disable(DWM_IRQ_PIN);
	printf("init exti ok!\r\n");

}


//void init_structure_array(void)
//{
//	memset(uwbUpUserData[UWB_FIFO_MAX],0,sizeof(uwbUpUserData));
//}
static u8 motStatus = 0,enterNfcFound = 0;
void control_mot_pin(uint8_t controlPar)
{
	if(controlPar == 0)
	{
		nrf_gpio_pin_clear(MOT_PIN);
		motStatus = 0;
	}
	else if(controlPar == 1)
	{
		if(!enterNfcFound)nrf_gpio_pin_set(MOT_PIN); //�������nfcѰ��״̬�����Ȳ�������
		motStatus = 1;
	}
	else if(controlPar == 2)
	{
		nrf_gpio_pin_toggle(MOT_PIN);
		motStatus = !motStatus;
	}
}

void pause_mot(void) //��ͣ������
{
	enterNfcFound = 1;
	if(motStatus == 1)
		nrf_gpio_pin_clear(MOT_PIN);
}
void restore_mot(void) //�ָ�ԭ����״̬
{
	enterNfcFound = 0;
	if(motStatus == 1)
		nrf_gpio_pin_set(MOT_PIN);
}
//unsigned char Music_Two[] ={0x1A,0x67, 0x19,0x03, 0x1A,0x03, 0x0F,0x02, 0x00,0x00};
//unsigned char Music_Two_ed[] ={0x0F,0x02,0x1A,0x03, 0x19,0x03, 0x1A,0x67, 0x00,0x00};
unsigned char Music_powerOn_15[] ={ 0x15,0x02, 0x19,0x02, 0x00,0x00 };
unsigned char Music_shutDown_51[] ={ 0x19,0x02, 0x15,0x02, 0x00,0x00 };
								  
void gpio_output(uint32_t pin_number)
{
	nrf_gpio_cfg(
        pin_number,
        NRF_GPIO_PIN_DIR_OUTPUT,
        NRF_GPIO_PIN_INPUT_DISCONNECT,
		NRF_GPIO_PIN_PULLUP,
        NRF_GPIO_PIN_S0S1,
        NRF_GPIO_PIN_NOSENSE);
	
	nrf_gpio_pin_set(pin_number);  //������Ϊ�ߵ�ƽ������Ĭ��Ϊ�͵�ƽ
}	

void gpio_set_low(uint32_t pin_number)
{
	//nrf_gpio_cfg_output(pin_number);
	
	nrf_gpio_cfg(
        pin_number,
        NRF_GPIO_PIN_DIR_OUTPUT,
        NRF_GPIO_PIN_INPUT_DISCONNECT,
		NRF_GPIO_PIN_NOPULL,
        NRF_GPIO_PIN_H0H1,
        NRF_GPIO_PIN_NOSENSE);
	
	nrf_gpio_pin_clear(pin_number);  //������Ϊ�ߵ�ƽ������Ĭ��Ϊ�͵�ƽ
}	

u8 SignatureC = 14; //8
u8 octachordC = 2;
u16 speedC = 120;

//����IO��������
void set_io_drive(uint32_t  pin_number ,nrf_gpio_pin_drive_t drive)
{
	NRF_GPIO_Type * reg = nrf_gpio_pin_port_decode(&pin_number);
	reg->PIN_CNF[pin_number] &= ~GPIO_PIN_CNF_DRIVE_Msk;
    reg->PIN_CNF[pin_number] |= ((uint32_t)drive << GPIO_PIN_CNF_DRIVE_Pos);
}


void set_iic_drive_h(void)
{
	set_io_drive(IICS	,NRF_GPIO_PIN_H0H1);
	set_io_drive(IICD	,NRF_GPIO_PIN_H0H1);
}


void user_gpio_init(uint32_t init_flags)
{
    nrf_gpio_cfg_output(VC1_PIN);
    nrf_gpio_cfg_output(VC2_PIN);
    gpio_set_low(LED_GRE);
    gpio_set_low(LED_RED);
    nrf_gpio_cfg_output(LED_GRE);
    nrf_gpio_cfg_output(LED_RED);
//  uint32_t loop_i=0;
//	
//	//������800ms
//	gpio_output(LCD_EN);
//	LCD_OFF;
//	gpio_output(LCD_RESET); 
//	LCD_RESET_L;
//	gpio_output(LCD_EN);
//	
//	//��ֹͨ��IO��©��
//	gpio_set_low(IICS);
//	gpio_set_low(IICD);
//	gpio_set_low(IIC_INT);
//	gpio_set_low(LCD_CS);
//	gpio_set_low(LCD_BL);
//	
//	gpio_set_low(LCD_SCLK);
//	gpio_set_low(LCD_MOSI);
//	gpio_set_low(LCD_MISO);
//	gpio_set_low(LCD_CMD);
//	gpio_set_low(LCD_TE);
//	
//	NFC_RESET_L;
//	
//	nrf_delay_ms(800);
//	
//	nrf_gpio_cfg_output(LED_GRE);

//	nrf_gpio_cfg_output(HEART_5VEN_PIN);
//	drv_hrt_5v_disable();
//	nrf_gpio_cfg_input(LCD_TE,NRF_GPIO_PIN_PULLDOWN);
//	nrf_gpio_cfg_output(MOT_PIN);
//	
//	RED_LED_ON;
//	nrf_gpio_pin_set(MOT_PIN);
//	nrf_delay_ms(500);
//	RED_LED_OFF;
//	nrf_gpio_pin_clear(MOT_PIN);

//	/////////////////////////�𶯺���������
//	nrf_gpio_cfg_output(BUZZER_PIN);

//	Play(Music_powerOn_15,SignatureC,octachordC,speedC);
//	nrf_gpio_pin_clear(BUZZER_PIN);
	///////////////////////////////
	
}




/*
0���ر�
1:��
2����ת
*/
void control_red_green_pin(uint8_t controlPar)
{
	if(controlPar == 0)
	{
		nrf_gpio_pin_set(LED_GRE);
	}
	else if(controlPar == 1)
	{
		nrf_gpio_pin_clear(LED_GRE);
	}
	else if(controlPar == 2)
	{
		nrf_gpio_pin_toggle(LED_GRE);
	}
}
	
void control_led_red_pin(uint8_t controlPar)
{
	if(controlPar == 0)
	{
		nrf_gpio_pin_set(LED_RED);
	}
	else if(controlPar == 1)
	{
		nrf_gpio_pin_clear(LED_RED);
	}
	else if(controlPar == 2)
	{
		nrf_gpio_pin_toggle(LED_RED);
	}
}