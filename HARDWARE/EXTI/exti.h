#ifndef _EXTI_H
#define _EXTI_H

#include "nrf_drv_gpiote.h"
#include "sys.h"

typedef struct{
    u8 heartRateNow; //��ǰ����
    u32 heartRateSum; //һСʱ�ڵ����ʺ�
    u8 spo2Now; //��ǰѪ��
    u32 spo2Sum; //һСʱ�ڵ�Ѫ����
    s8 temperatureNow; //��ǰ�¶�
    u16 AirPressure; //��ǰ��ѹ
    u8 batteryLevelNow;//��ǰ����
    u32 stepCount;//һ��Ĳ����ܺͣ�0������
    u16 secondCount;//�ɼ���������
} sensorData_t;

typedef struct{
u8 DW1000_IC;
u8 GNSS_Module;
u8 IMU_IC1;
u8 EXTERNAL_FLASH_0;	//外部flash 1
u8 EXTERNAL_FLASH_1;	//外部flash 2
u8 EXTERNAL_FLASH_2;	//外部flash 3
u8 MAGNETIC_SENSOR;	 // 磁力计
u8 HEART_RATE; //心率
u8 AIR_PRESSURE; //气压
u8 LCD;
u8 NFC_STATUS;
} tag_status_t; //标签的状态


//////////////heart ic 
void op_lcd_bl(u8 lcdFlag);
//////////////

#define VC1_PIN         NRF_GPIO_PIN_MAP(1,0)
#define VC2_PIN         NRF_GPIO_PIN_MAP(0,24)

#define VC1_H           nrf_gpio_pin_set(VC1_PIN)      //SPIÆ¬Ñ¡ÐÅºÅ
#define VC1_L           nrf_gpio_pin_clear(VC1_PIN) 
#define VC2_H           nrf_gpio_pin_set(VC2_PIN)      //SPIÆ¬Ñ¡ÐÅºÅ
#define VC2_L           nrf_gpio_pin_clear(VC2_PIN) 

//////DW1000
#define WAKEUP_PIN     13
#define EXTON_PIN      12
//////������������
#define MOT_PIN        8
//////����������
#define BUZZER_PIN 		 30
//////PA power
#define PA3V3EN_PIN 	 25
////
#define HEART_5VEN_PIN NRF_GPIO_PIN_MAP(1,12)
#define HEART_5V_ON       nrf_gpio_pin_set(HEART_5VEN_PIN)
#define HEART_5V_OFF      nrf_gpio_pin_clear(HEART_5VEN_PIN) 
////
//���ߵ�LED���ţ����水ʵ�ʵ�·����
#define NFC_RESET     NRF_GPIO_PIN_MAP(0,22)
#define NFC_IRQ       NRF_GPIO_PIN_MAP(0,26)
#define NFC_RESET_H 	gpio_output(NFC_RESET)
#define NFC_RESET_L		gpio_set_low(NFC_RESET)


#define IICS        NRF_GPIO_PIN_MAP(1,8)
#define IICD        NRF_GPIO_PIN_MAP(1,9)

#define	 IIC_INT    NRF_GPIO_PIN_MAP(1,7)
#define	 LCD_SCLK		NRF_GPIO_PIN_MAP(1,2)
#define	 LCD_MOSI		NRF_GPIO_PIN_MAP(1,1)
#define	 LCD_MISO   NRF_GPIO_PIN_MAP(1,1)
#define	 LCD_CMD		NRF_GPIO_PIN_MAP(1,3)
#define	 LCD_CS			NRF_GPIO_PIN_MAP(1,5)
#define	 LCD_BL			NRF_GPIO_PIN_MAP(1,6)
#define	 LCD_RST		NRF_GPIO_PIN_MAP(1,4)


////
#define LCD_EN        NRF_GPIO_PIN_MAP(0,23)
#define LCD_RESET     NRF_GPIO_PIN_MAP(1,4)
#define LCD_BL        NRF_GPIO_PIN_MAP(1,6)
#define LCD_TE        NRF_GPIO_PIN_MAP(1,0)

#define LCD_RESET_H 	nrf_gpio_pin_set(LCD_RESET)
#define LCD_RESET_L		nrf_gpio_pin_clear(LCD_RESET)


#define LCD_OFF				nrf_gpio_pin_set(LCD_EN)
#define LCD_ON				gpio_set_low(LCD_EN)


#define LED_GRE        NRF_GPIO_PIN_MAP(0,20)
#define LED_RED        NRF_GPIO_PIN_MAP(0,22)


#define RED_LED_ON		control_red_green_pin(1)
#define RED_LED_OFF 	control_red_green_pin(0)
#define RED_LED_TOGGLE 	control_red_green_pin(2)

#define BLUE_LED_ON 	nrf_gpio_pin_clear(LED_BLUE)
#define BLUE_LED_OFF	nrf_gpio_pin_set(LED_BLUE)

///////////////
#define LCD_CONTROL_DATA 	gpio_set_low(LCD_CMD_PIN)
#define LCD_DISPLAY_DATA	gpio_output(LCD_CMD_PIN)
////////////////

#define CHARGE_IN_PIN  NRF_GPIO_PIN_MAP(0,14) //charge input detect pin
#define STAT1_IN_PIN   NRF_GPIO_PIN_MAP(1,11)

#define GPS_POWER_EN_PIN 26 //GPS module power control

#define GPS_POWER_ON nrf_gpio_pin_clear(GPS_POWER_EN_PIN)
#define GPS_POWER_OFF nrf_gpio_pin_set(GPS_POWER_EN_PIN)



#define IMU_INT1_PIN NRF_GPIO_PIN_MAP(0,12)
#define IMU_INT2_PIN NRF_GPIO_PIN_MAP(0,2)
#define HEART_INT_PIN  NRF_GPIO_PIN_MAP(1,7)

//#define KEY_BACK 	 24
#define KEY_NEXT  	 NRF_GPIO_PIN_MAP(0,31)
#define KEY_BACK  	 NRF_GPIO_PIN_MAP(0,24)
#define KEY_CONFIRM		NRF_GPIO_PIN_MAP(0,27)

void EXTI_Init(void);

void DW1000_Enter_Sleep_Check(void);
void advertising_start(void);
u8 alarm_process(void);
void charge_lcd_indicate_control(void);
void boot_up(void); //����
void tag_self_test(void);
void shut_down(void);

void control_red_green_pin(uint8_t controlPar);
void control_led_red_pin(uint8_t controlPar);
void user_gpio_init(uint32_t init_flags);
void control_mot_pin(uint8_t controlPar);
void sendPeriodData(void);
void button_success_feedback(void);
void gpio_output(uint32_t pin_number);
void gpio_set_low(uint32_t pin_number);
extern u8 heartIRQFlag;
extern sensorData_t sensorData;

void pause_mot(void); //暂停马达震动
void restore_mot(void); //恢复原来的状态

void op_noStore_lcd_bl(u8 lcdFlag);
void restore_lcd_bl(void); //恢复原来的状态

void set_io_drive(uint32_t  pin_number ,nrf_gpio_pin_drive_t drive);
void set_spi_drive_h(void);
void set_iic_drive_h(void);
extern tag_status_t tag_status;
extern u8 sosAlarmTypeFlag;
#define TAG_MOVING 0
#define TAG_STATIC 1

#define USB_CONNECT    1
#define USB_DISCONNECT 2
#define CHARGING       3
#define FULL_CHARGE    4

#define SHUTDOWN_TIME 4 //�ػ�ʱ�䣨unit:second��
#endif
