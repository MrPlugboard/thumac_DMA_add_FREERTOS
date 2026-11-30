#ifndef _NRF_FLASH_H
#define _NRF_FLASH_H

#include "sys.h"

#include "nrf_fstorage.h"
#include "nrf_sdh.h"
#include "nrf_sdh_ble.h"
#include "nrf_fstorage_sd.h"



/*
	注意：目前使用DFU的双区模式，所以用户程序实际占用大小需要乘2
*/
//只用到数字，仅需0x3A之前的数据，多的可以覆盖
//只用到大写字母，仅需0x5B之前的数据，多的可以覆盖
//#define   MAIN_TIME_FONT_ADDR  						0xA8000 // Alibaba-puh-Normal-54 0x000F0000 - 0x27000 = 516 KB RAM 245Kb
//////58*7*41 = 0x4106  === 0x4500 + 0xA8000 = 0xAC500
//#define   SENSOR_FONT_12_ADDR  						0xAD000 //Sy-12
//// 58*2*15 = 0x6CC    === 0x1300 + 0xAC200 = AD500
//#define   SENSOR_FONT_26_ADDR  						0xAE500 //0x5000


#define IMG_ADDR 0xD5000


//#define   MAIN_TIME_FONT_ADDR  						0xE3B00 // Alibaba-puh-Normal-54 0xA8000 - 0x27000 = 804 KB RAM 245Kb 0xC9000
//////58*7*41 = 0x4106  === 0x4500 + 0xA8000 = 0xAC500
//#define   SENSOR_FONT_12_ADDR  						0xE8B00 //Sy-12
//// 58*2*15 = 0x6CC    === 0x1300 + 0xAC200 = AD500
//#define   SENSOR_FONT_26_ADDR  						0xEA000 //0x5000


///////////////////////////////////////////////user data define
#define   USER_DATA_ADDR 					0x000F0000	 // 

//////////////////////////////////////////end
#define   LICENS_ADDR 						0x000F1000	 // license：42byte
#define   ANCHOR_POSITION_INFO_ADDR  0x000F2000	 //0x00072000//
#define   TAG_DEVICE_STATUS_ADDR  	 0x000F4000  //0x00074000//
#define   TAG_RUN_LOG_ADDR  				 0x000F5000  //0x00075000//
#define   TAG_CONFIG_USER_ADDR 			 0x000F6000	 //0x00076000// 
#define   TAG_CONFIG_BACKUP_ADDR  	 0x000F7000  //0x00077000
#define   TAG_BOOTLOADER  					 0x000F8000  //0x00078000//

/*
	注意：目前使用DFU的双区模式，所以用户程序实际占用大小需要乘2
*/


#define FLASH_PAGE_SIZE    	 (0x1000)  				// 闪存页大小
#define FLASH_SECTOR_SIZE		 (FLASH_END_ADDR - FLASH_START_ADDR)

#define FLASH_START_ADDR   0x000F0000  // 闪存起始地址

#define FLASH_TAG_CONFIG_ADDR	0x000F1000

#define FLASH_END_ADDR     0x000F7000  // 闪存结束地址


void user_read_flash(u32 readAddr, u8 * readBuff, u16 readByteLength);
static void fstorage_evt_handler(nrf_fstorage_evt_t * p_evt);
void user_fstorage_init(void);
void fstorage_write_tag_cfg(u32 flash_addr);
void user_erase_page_flash(u32 pageStartAddr, u32 pageNumber);
void user_write_flash(u32 writeAddr, u32 * writeBuff, u16 writeByteLength);
void user_read_flash(u32 readAddr, u8 * readBuff, u16 readByteLength);
void user_write_flash_reset_operate(void);

#endif
