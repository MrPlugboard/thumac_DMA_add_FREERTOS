#ifndef __GD25QXX_H
#define __GD25QXX_H

#include "sys.h"
typedef struct 
{
	u32 timeUnix;
	u16 heartRate; //心率
	u16 airPressure; //气压
}heartRate_Pressure_t;

typedef struct 
{
	u32 timeUnix;
	u32 stepCount; //步数
}step_count_t;

typedef struct 
{
	u32 heartRate_air_write_addr;
	u32 stepCount_write_addr; //步数
}gd25qxx_write_addr_t; //flash的写入地址

typedef struct 
{
short  raw_acc_xyz[3];
short  raw_gyro_xyz[3];
short	 imu_stamp;
//short  mag_data_xyz[3];
}imu9axis_data_t; //flash的写入地址

typedef struct 
{
	unsigned long uinixTimeStamp;
	unsigned long saveAddrNumber;	
}imuTimeStamp_t; //imu数据时间戳

//gd25QX系列/Q系列芯片列表	   
#define GD25Q128E
//#define GD25Q32E

#ifdef GD25Q128E
#define	GD25QX_MAX_ADDR					0xFFFFFF 
#endif

#ifdef GD25Q32E
#define	GD25QX_MAX_ADDR					0x3FFFFF 
#endif
////////////////////////////////////////////////////////////////////////////////// 
//指令表
#define CMD_Write_Enable                  0x06
#define CMD_Write_Disable                 0x04
#define CMD_Volatile_SR_Write_Enable      0x50
#define CMD_Read_Status_Register_1        0x05 // (S7-S0)                                       (continuous)
#define CMD_Read_Status_Register_2        0x35 // (S15-S8)                                      (continuous)
#define CMD_Read_Status_Register_3        0x15 // (S23-S16)                                     (continuous)
#define CMD_Write_Status_Register_1       0x01 // (S7-S0)
#define CMD_Write_Status_Register_2       0x31 // (S15-S8)
#define CMD_Write_Status_Register_3       0x11 // (S23-S16)
#define CMD_Read_Data                     0x03 // A23-A16  A15-A8   A7-A0   (D7-D0) (Next byte) (continuous)
#define CMD_Fast_Read                     0x0B // A23-A16  A15-A8   A7-A0   dummy   (D7-D0)     (continuous)
#define CMD_Dual_Output_Fast_Read         0x3B // A23-A16  A15-A8   A7-A0   dummy   (D7-D0)     (continuous)
#define CMD_Dual_IO_Fast_Read             0xBB // A23-A8   A7-A0,M7-M0 (D7-D0) Next byte Next byte (continuous)
#define CMD_Quad_Output_Fast_Read         0x6B // A23-A16  A15-A8   A7-A0   dummy   (D7-D0)     (continuous)
#define CMD_Quad_IO_Fast_Read             0xEB // A23-A0,M7-M0 dummy (D7-D0) Next byte Next byte (continuous)
#define CMD_Quad_IO_Word_Fast_Read        0xE7 // A23-A0,M7-M0 dummy (D7-D0) Next byte Next byte (continuous)
#define CMD_Continuous_Read_Mode_Reset    0xFF
#define CMD_Page_Program                  0x02 // A23-A16  A15-A8   A7-A0   (D7-D0) Next byte    continuous
#define CMD_Quad_Page_Program             0x32 // A23-A16  A15-A8   A7-A0   (D7-D0) Next byte    continuous
#define CMD_Fast_Page_Program             0xF2 // A23-A16  A15-A8   A7-A0   (D7-D0) Next byte    continuous
#define CMD_Sector_Erase                  0x20 // A23-A16  A15-A8   A7-A0
#define CMD_Block_Erase_32K               0x52 // A23-A16  A15-A8   A7-A0
#define CMD_Block_Erase_64K               0xD8 // A23-A16  A15-A8   A7-A0
#define CMD_Chip_Erase                    0x60 // <<-- command 0xC7 can also be used <<
#define CMD_Enable_Reset                  0x66
#define CMD_Reset                         0x99
#define CMD_Program_Erase_Suspend         0x75
#define CMD_Program_Erase_Resume          0x7A
#define CMD_Deep_Power_Down               0xB9
#define CMD_Manufacturer_Device_ID        0x90 //  0x00    0x00     0x00   (MID7-MID0) (DID7-DID0) (continuous)
#define CMD_Manufacturer_Device_ID_DUAL   0x92 // A23-A8   A7-A0,M7-M0 MID7-MID0,DID7-DID0        (continuous)
#define CMD_Manufacturer_Device_ID_QUAD   0x94 // A23-A0,M7-M0 dummy,MID7-MID0,DID7-DID0          (continuous)
#define CMD_Read_Unique_ID                0x4B // 0x00     0x00     0x00    dummy   (UID7-UID0) (continuous)
#define CMD_High_Performance_Mode         0xA3 // dummy    dummy    dummy
#define CMD_Read_Serial_Flash_Disc_Param  0x5A // A23-A16  A15-A8   A7-A0   dummy       (D7-D0) (continuous)
#define CMD_Read_Identification           0x9F // (MID7-M0) (JDID15-JDID8) (JDID7-JDID0)        (continuous)
#define CMD_Erase_Security_Registers      0x44 // A23-A16  A15-A8   A7-A0
#define CMD_Program_Security_Registers    0x42 // A23-A16  A15-A8   A7-A0   (D7-D0) (D7-D0)      continuous
#define CMD_Read_Security_Registers       0x48 // A23-A16  A15-A8   A7-A0   dummy (D7-D0)       (continuous)
#define CMD_Release_From_Deep_Power_Down_And_Read_Device_ID  0xAB // dummy  dummy dummy (DID7-DID0) (continuous)
#define CMD_Release_From_Deep_Power_Down  0xAB
	
#define	BLOCK_size_64k_addr               0x010000 //  64 blocks  in a device
#define	BLOCK_size_32k_addr               0x008000 // 128 blocks  in a device
#define	SECTOR_size_addr                  0x001000 //  1k sectors in a device
#define	PAGE_size_addr                    0x000100 // 16k pages   in a device
	
#define	NUM_BLOCKS_size_64k               64    //  64 blocks  in a device
#define	NUM_BLOCKS_size_32k               128   // 128 blocks  in a device
#define	NUM_SECTORS                       1024  //  1k sectors in a device
#define	NUM_PAGES                         16384 // 16k pages   in a device

//////////////////////
#define GD25QX_WRITE_ADDR				0x00000

#define GD25QX_HEART_RATE_PRESSURE_ADDR 				0x00000  //血氧气压96个扇区
#define GD25QX_STEP_COUNT_ADDR 		    					0x00000 //计步地址 96个扇区

#define GD25QX_LCD_INTERFACE_ADDR 		    			0x00000 	//图片 60k * 68

#define GD25QX_LCD_ICON_START_NUM		50

//字库 思源12pt——16*16
#define GD25QX_FONT16PT0_ADDR 		    								0x400000	//字库1-0 //高阈值
#define GD25QX_FONT16PT1_ADDR 		    								0x450000	//字库1-1 //中阈值
#define GD25QX_FONT16PT2_ADDR 		    								0x4A0000	//字库1-2 //低阈值

//字库 思源15pt——24*24
#define GD25QX_FONT24PT0_ADDR 		    								0x500000	//字库2-0 //高阈值
#define GD25QX_FONT24PT1_ADDR 		    								0x600000	//字库2-1 //中阈值
#define GD25QX_FONT24PT2_ADDR 		    								0x700000	//字库2-2 //低阈值

//字库ASCLL
#define GD25QX_FONT26PT0_ADDR 		    								0x800000  //字库3-0
#define GD25QX_FONT26PT1_ADDR 		    								0x810000  //字库3-0
#define GD25QX_FONT26PT2_ADDR 		    								0x820000  //字库3-0

#define GD25QX_FONT64PT0_ADDR 		    								0x830000  //字库3-0
#define GD25QX_FONT64PT1_ADDR 		    								0x860000  //字库3-0
#define GD25QX_FONT64PT2_ADDR 		    								0x890000  //字库3-0



#define GD25QX_FONT_26_ADDR 		    						0x2D0000	//字库2

//////////////////
void GD25QXX_Init(void);
u16  GD25QXX_ReadID(u32 cs_pin_number);  	    		//读取FLASH ID
u8 GD25QXX_ReadSR(u8 regno, u32 cs_pin_number);             //读取状态寄存器 

void GD25QXX_Write_SR(u8 regno,u8 sr, u32 cs_pin_number);   //写状态寄存器
void GD25QXX_Write_Enable(u32 cs_pin_number);		//写使能 
void GD25QXX_Write_Disable(u32 cs_pin_number);		//写保护

void GD25QXX_Read(u8* pBuffer,u32 ReadAddr,u16 NumByteToRead,u32 cs_pin_number);     //读取flash

void GD25QXX_Write(u8* pBuffer,u32 WriteAddr,u16 NumByteToWrite, u32 cs_pin_number);//写入flash

void GD25QXX_Erase_Chip(u32 cs_pin_number);    	  	//整片擦除
void GD25QXX_Erase_Sector(u32 Dst_Addr, u32 cs_pin_number); //扇区擦除
void GD25QXX_Wait_Busy(u32 cs_pin_number, u16 waitTimeOut);  //等待空闲
void GD25QXX_PowerDown(u32 cs_pin_number);      	//进入掉电模式

u8 GD25QXX_Order_Read_8byte(u8* pBuffer, u32 readStartAddr, u8 readStatus,u32 cs_pin_number);
u8 gd25qxxe_is_FF(u8 * buffer, u16 length);
void GD25QXX_Write_LCD_Data(u8* pBuffer,u8 lcdInterfaceNmb, u32 write_start_addr); //写开始地址
void GD25QXX_Read_LCD_Data(u8* pBuffer,u8 lcdInterfaceNmb, u32 read_start_addr); //写开始地址
void judge_external_flash_status(u32 csPinNumber);
void GD25QXX_Read_ICON_Data(u8* pBuffer,u8 lcdInterfaceNmb, u32 read_start_addr);
	
#endif
