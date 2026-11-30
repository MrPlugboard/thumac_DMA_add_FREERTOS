#ifndef __SPI_H
#define __SPI_H
#include "sys.h"
#include "nrf_drv_spi.h"
#include "nrf_delay.h"
#include "twi_user.h"
//////////////////////////////////////////////////////////////////////////////////	 
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//ALIENTEK STM32F429开发板
//SPI驱动代码	   
//正点原子@ALIENTEK
//技术论坛:www.openedv.com
//创建日期:2016/1/16
//版本：V1.1
//版权所有，盗版必究。
//Copyright(C) 广州市星翼电子科技有限公司 2014-2024
//All rights reserved									  
////////////////////////////////////////////////////////////////////////////////// 	
#define SPIM0_INSTANCE  0   
#define SPIM1_INSTANCE  1
#define SPIM2_INSTANCE  2
#define SPIM3_INSTANCE  3
///////////////////////////////////
#define UWB_SCK_PIN 		NRF_GPIO_PIN_MAP(1,2)
#define UWB_MISO_PIN 		NRF_GPIO_PIN_MAP(1,6)
#define UWB_MOSI_PIN  		NRF_GPIO_PIN_MAP(1,4)
#define UWB_SS_PIN   		NRF_GPIO_PIN_MAP(0,23)
///////////////////////////////////////
#define LCD_SCK_PIN 		NRF_GPIO_PIN_MAP(1,2)
#define LCD_MOSI_PIN 		NRF_GPIO_PIN_MAP(1,1)
#define LCD_MIS0_PIN 		NRF_GPIO_PIN_MAP(1,10)
#define LCD_CMD_PIN  		NRF_GPIO_PIN_MAP(1,3)
#define LCD_SS_PIN   		NRF_GPIO_PIN_MAP(1,5)
//////////////////////////////////
#define IMU_SCK_PIN 	    NRF_GPIO_PIN_MAP(0,5)
#define IMU_MISO_PIN 		NRF_GPIO_PIN_MAP(0,12)
#define IMU_MOSI_PIN  		NRF_GPIO_PIN_MAP(0,7)
#define IMU_SS1_PIN   		NRF_GPIO_PIN_MAP(0,27)
////////////////////////////////////////
#define SET_GPIO(A)   NRF_GPIO->OUTSET = (1UL << (A)) 
#define CLEAR_GPIO(A) NRF_GPIO->OUTCLR = (1UL << (A))
#define READ_GPIO(A)   NRF_GPIO->IN&(1<<(A))
#define OUTPUT_GPIO(A) nrf_gpio_cfg_output(A)
#define INPUT_GPIO(A) nrf_gpio_cfg_input(A,NRF_GPIO_PIN_NOPULL)
//////////////////////////////
#define FLASH_SS_PIN  		NRF_GPIO_PIN_MAP(1,13)

#define FLASH_SS1_PIN  		NRF_GPIO_PIN_MAP(1,14)

#define FLASH_SS2_PIN  		NRF_GPIO_PIN_MAP(1,15)

//////////////////////////////
#define DW1000_RSTn         NRF_GPIO_PIN_MAP(1,1)
#define DWM_IRQ_PIN         NRF_GPIO_PIN_MAP(0,25)
#define DW_CSN_H         nrf_gpio_pin_set(UWB_SS_PIN)      //SPI片选信号
#define DW_CSN_L         nrf_gpio_pin_clear(UWB_SS_PIN) 
#define DW1000_RSTn_H    nrf_gpio_cfg_input(DW1000_RSTn,NRF_GPIO_PIN_NOPULL)
#define DW1000_RSTn_L    nrf_gpio_cfg(DW1000_RSTn,NRF_GPIO_PIN_DIR_OUTPUT,NRF_GPIO_PIN_INPUT_DISCONNECT,NRF_GPIO_PIN_PULLDOWN,NRF_GPIO_PIN_S0S1,NRF_GPIO_PIN_NOSENSE)//nrf_gpio_pin_clear(DW1000_RSTn) 
void SPIMx_Init(u8 spmx_instance, int frequency);
void  spi_imu_uninit(void);
void  spi_uwb_uninit(void);
void  spi_lcd_uninit(void);
u8 SPI0_ReadWriteByte(u8 TxData);
u8 hal_spi(uint8_t wr_data);
void SPI_IO_Init(int frequency);
extern nrf_drv_spi_t spi1;
void Show_Font(u16 x,u16 y,u8 *font,u8 size,u8 mode);
int8_t nrf_spim3_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *write_data, uint16_t len);
int8_t nrf_spim3_read(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len);
int8_t nrf_spim3_lcd_read(uint32_t pin_number, uint8_t * p_tx_buffer, uint16_t tx_buffer_length, uint8_t * p_rx_buffer,uint16_t rx_buffer_length);
int8_t nrf_spim1_transfer(uint32_t pin_number,uint8_t * p_tx_buffer, uint16_t tx_buffer_length, uint8_t * p_rx_buffer,uint16_t rx_buffer_length);
int8_t nrf_spim3_transfer(uint32_t pin_number, uint8_t * p_tx_buffer, uint16_t tx_buffer_length, uint8_t * p_rx_buffer,uint16_t rx_buffer_length);
extern volatile u8 spim1_xfer_done;
void spim1_rtos_init(void);
int8_t nrf_spim1_read(uint32_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len);

int8_t nrf_spim1_write(uint32_t dev_addr, uint8_t reg_addr, uint8_t *write_data, uint16_t len);
#endif
