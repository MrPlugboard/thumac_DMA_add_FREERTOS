/* 07/13/2019 Copyright Tlera Corporation

    Created by Kris Winer

  This sketch uses SDA/SCL on pins 21/20 (Dragonfly default), respectively, and it uses the Dragonfly STM32L476RE Breakout Board.
  The ICM42605 is a sensor hub with embedded accel and gyro, here used as 6 DoF in a 9 DoF absolute orientation solution.

  Library may be used freely and without limit with attribution.

*/

#ifndef __ICM426XX_H__
#define __ICM426XX_H__


#include <stdint.h>
#include "Icm426xxDefs.h"
#include "Icm426xxTransport.h"
#include "Icm426xxDriver_HL.h"
#include "Icm426xxDriver_HL_apex.h"
#include "Icm426xxSelfTest.h"

#include "timer.h"
#include "rtc.h"
#include "spi.h"
#include "gd25qxx.h"
#define LOGNAME "ICM426XX"
//#define TEST_IMU_MAGNETIC_MODE

#ifndef M_PI
#define M_PI	(3.14159265358979323846f)
#endif
#ifndef ONE_G
#define ONE_G	(9.807f)
#endif

#pragma pack(1)
typedef struct{
	unsigned char head1; // 0xEB;
	unsigned char head2; // 0x90;
	unsigned short length; // 36, length of "the left of this msg"
    
	unsigned long time_stamp;
	float gyro[3];
	float acc[3];
    
	unsigned char type;  // 0x01  IMU
	unsigned char msg_cnt;
	unsigned char crc_sum;  // crc_sum from "length" to "msg_cnt"
} ImuDataMsgTypeDef;
#pragma pack() // revert pack settings

typedef struct{
	char showImuMsgLine1[30];
	char showImuMsgLine2[20];
	unsigned char sample500msFlag;
	unsigned char imuDataControlButtonFlag; //1 按下确认按钮 2：重新发送一次数据
	unsigned long imuDataFlashNumbers;
	unsigned char imuWorkStatus;
} imuSampleStatus_t;

void imu_read_xyz_printf(void);
uint64_t inv_icm426xx_get_time_us(void);
void inv_icm426xx_sleep_us(uint32_t us);
void init_icm40607_user(void);
void dev_get_acc_gyro_fifo_data(void);
void open_imu_save2_flash(void);
u16 get_step_count_one_day(void);
void disable_icm40607(void);
void reset_icm40607(void);

unsigned char get_wom_int_status(void);
extern imu9axis_data_t imu9AxisData[SAVE_DATA_NUMBER]; //1s锟芥储一锟斤拷
extern u16 imuDataNumber;
extern imuSampleStatus_t imuSampleStatus;
extern u8 fallDynamicFlag; //跌落后的运动检测

#endif
