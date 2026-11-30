/* 09/23/2017 Copyright Tlera Corporation

    Created by Kris Winer

  This sketch uses SDA/SCL on pins 21/20 (Butterfly default), respectively, and it uses the Butterfly STM32L433CU Breakout Board.
  The ICM426XX is a sensor hub with embedded accel and gyro, here used as 6 DoF in a 9 DoF absolute orientation solution.

  Library may be used freely and without limit with attribution.

*/

#include <stdint.h>
#include "icm426xx_user.h"
#include "user_ble_api.h"
#include "si117x_config.h"
#include "drv_hrt.h"

#include "common.h"

struct inv_icm426xx icm426xxEample;
imu9axis_data_t imu9AxisData[SAVE_DATA_NUMBER] = {0};
u16 imuDataNumber=0;
imuSampleStatus_t imuSampleStatus = {0};
uint64_t inv_icm426xx_get_time_us(void)
{
	return 0;
}

u8 ICM426XX_whoami(uint8_t *who_am_i)
{
	return inv_icm426xx_read_reg(&icm426xxEample, MPUREG_WHO_AM_I, 1, who_am_i);
}

short 			raw_acc_xyz[3];
short 			raw_gyro_xyz[3];
static u8 imuIntFlag =0;


void sensor_event_cb_user(inv_icm426xx_sensor_event_t * event)
{
	imuIntFlag = 1;
	if(imuDataNumber < SAVE_DATA_NUMBER)
	{
		imu9AxisData[imuDataNumber].raw_acc_xyz[0] = event->accel[0];
		imu9AxisData[imuDataNumber].raw_acc_xyz[1] = event->accel[1];
		imu9AxisData[imuDataNumber].raw_acc_xyz[2] = event->accel[2];
		imu9AxisData[imuDataNumber].raw_gyro_xyz[0] = event->gyro[0];
		imu9AxisData[imuDataNumber].raw_gyro_xyz[1] = event->gyro[1];
		imu9AxisData[imuDataNumber].raw_gyro_xyz[2] = event->gyro[2];
		imu9AxisData[imuDataNumber].imu_stamp = event->timestamp_fsync;
		imuDataNumber++;
	}
}

/*
 * Icm426xx driver needs a sleep feature from external device. Thus inv_icm426xx_sleep_us
 * is defined as extern symbol in driver. Let's give its implementation here.
 * ESP32 implementation uses the system time do small delays.
 * This is going to burden the CPU, so for delays longer than
 * half of the FreeRTOS tick period, we use osSleep() macro, which calls vTaskDelay.
 */
void inv_icm426xx_sleep_us(uint32_t us)
{
	nrf_delay_us(us);
}

uint8_t ICM426XX_driver_init(struct inv_icm426xx_serif *icm_serif, char *devName)
{
	uint8_t who_am_i;
	char name[9];
	inv_icm426xx_init(&icm426xxEample, icm_serif, sensor_event_cb_user);
	ICM426XX_whoami(&who_am_i);

	if(who_am_i != ICM_WHOAMI) 
		return 0;
	return 1;
}

static int nRF_write_reg(struct inv_icm426xx_serif *serif, uint8_t reg, uint8_t *buf, uint32_t len)
{
	return nrf_spim1_write(IMU_SS1_PIN, reg, buf, len);
}

static int nRF_HAL_read_reg(struct inv_icm426xx_serif *serif, uint8_t reg, uint8_t *buf, uint32_t len)
{
	reg |= 0x80;
	return nrf_spim1_read(IMU_SS1_PIN, reg, buf, len);
}

void init_icm40607_user(void)
{
	u8 regTemp,who_am_i;
	ICM426XX_APEX_CONFIG0_DMP_ODR_t apex_frequency;
	struct inv_icm426xx_serif serif = {0};
	char icmName[9] = {0};

		
	ICM426XX_SMD_CONFIG_WOM_INT_MODE_t wom_int;
	ICM426XX_SMD_CONFIG_WOM_MODE_t wom_mode;
	icm426xxEample.transport.serif.read_reg = serif.read_reg = nRF_HAL_read_reg;
	icm426xxEample.transport.serif.write_reg = serif.write_reg = nRF_write_reg;
	icm426xxEample.transport.serif.max_read = serif.max_read = 1024 * 32;	 /* maximum number of bytes allowed per serial read */
	icm426xxEample.transport.serif.max_write = serif.max_write = 1024 * 32; /* maximum number of bytes allowed per serial write */
	icm426xxEample.transport.serif.serif_type = serif.serif_type = ICM426XX_UI_SPI4;
	
	tag_status.IMU_IC1 =ICM426XX_driver_init(&serif, icmName);
//	if(tag_status.IMU_IC1)
//		printf("IMU OK\r\n");
//	else
//		printf("IMU ERROR\r\n");

	inv_icm426xx_enable_smd(&icm426xxEample);
	inv_icm426xx_enable_accel_low_noise_mode(&icm426xxEample);
	inv_icm426xx_enable_gyro_low_noise_mode(&icm426xxEample);

}
static unsigned short acc_lsb_div = 0;
static unsigned short gyro_lsb_div = 0;
void imu_read_acc_gyro_xyz(float * acc_xyz, float * gyro_xyz)
{
	unsigned char	buf_reg[6];
	acc_lsb_div = (1<<12);
	gyro_lsb_div = 32;
	inv_icm426xx_get_data_from_registers(&icm426xxEample);
	
	acc_xyz[0] = (raw_acc_xyz[0]*ONE_G)/acc_lsb_div;
	acc_xyz[1] = (raw_acc_xyz[1]*ONE_G)/acc_lsb_div;
	acc_xyz[2] = (raw_acc_xyz[2]*ONE_G)/acc_lsb_div;
	
	gyro_xyz[0] = (raw_gyro_xyz[0]*1.0f)/gyro_lsb_div;
	gyro_xyz[1] = (raw_gyro_xyz[1]*1.0f)/gyro_lsb_div;
	gyro_xyz[2] = (raw_gyro_xyz[2]*1.0f)/gyro_lsb_div;
	

}
inv_icm426xx_apex_step_activity_t apexActivity ={0};

u16 get_step_count_one_day(void)
{
	u8 data;
	inv_icm426xx_get_apex_data_activity(&icm426xxEample, &apexActivity);
	return apexActivity.step_cnt;
}


void dev_get_acc_gyro_fifo_data(void)
{
	imuDataNumber = 0;
	memset((u8 *)imu9AxisData,0,sizeof(imu9AxisData));
	inv_icm426xx_get_data_from_fifo(&icm426xxEample);
}

unsigned char get_wom_int_status(void)
{
	static uint8_t status2,status1,status3;
	inv_icm426xx_read_reg(&icm426xxEample, MPUREG_INT_STATUS2, 1, &status2);

	if(status2 == 0x07) //判断�?否�?�于运动状�?
		return 1;
	else
		return 0;
	
}


void disable_icm40607(void)
{
	inv_icm426xx_disable_accel(&icm426xxEample);
	inv_icm426xx_disable_gyro(&icm426xxEample);
}
void reset_icm40607(void)
{
	inv_icm426xx_device_reset(&icm426xxEample);
}

#pragma pack(1)
typedef struct
{
    uint8_t head1;
    uint8_t head2;
    uint16_t length;

	int16_t gyr_cnt;
    int16_t raw_gyr_x[10];
	int16_t raw_gyr_y[10];
	int16_t raw_gyr_z[10];
	int16_t raw_acc_x[10];
	int16_t raw_acc_y[10];
	int16_t raw_acc_z[10];

    uint8_t type;
    uint8_t status;
    uint8_t msg_id;
    uint8_t crc;
} gyr_msg_t;
#pragma pack()

#pragma pack(1)
typedef struct
{
    uint8_t head1;
    uint8_t head2;
    uint16_t length;

	uint16_t raw_imu_stamp;
	int16_t raw_gyr_x;
	int16_t raw_gyr_y;
	int16_t raw_gyr_z;
	int16_t raw_acc_x;
	int16_t raw_acc_y;
	int16_t raw_acc_z;

    uint8_t type;
    uint8_t status;
    uint8_t msg_id;
    uint8_t crc;
} imu_msg_t;
#pragma pack()

static gyr_msg_t gyr_msg;
static imu_msg_t imu_msg;
static uint8_t imu_msg_id = 0;
char strble[256];

void get_imu_data( void (*cb) ( uint32_t len, uint8_t* buf ) )
{
	u16 magnetDataLength;
	dev_get_acc_gyro_fifo_data(); //???IMU????
	imu_msg.head1 = 0xeb;
	imu_msg.head2 = 0x90;
	imu_msg.length = 18;
	
	
	#ifdef IMU_INTER_READ_MODE
	if(imuDataNumber==0)
	{
		return ;
	}
	else if(imuDataNumber>1)
	{
		imuDataNumber=1;
	}
	#else
	// A lot imu data will be read out upon power on.
	if( imuDataNumber > 10 )
	{
		imuDataNumber = 10;
	}
	#endif
	{
		for( uint32_t i = 0; i < imuDataNumber; i++ )
		{
			imu_msg.raw_acc_x = imu9AxisData[i].raw_acc_xyz[0];
			imu_msg.raw_acc_y = imu9AxisData[i].raw_acc_xyz[1];
			imu_msg.raw_acc_z = imu9AxisData[i].raw_acc_xyz[2];
			
			imu_msg.raw_gyr_x = imu9AxisData[i].raw_gyro_xyz[0];
			imu_msg.raw_gyr_y = imu9AxisData[i].raw_gyro_xyz[1];
			imu_msg.raw_gyr_z = imu9AxisData[i].raw_gyro_xyz[2];
			
			imu_msg.raw_imu_stamp = imu9AxisData[i].imu_stamp;
			imu_msg.type = 0x37;
			imu_msg.status = 1;
			imu_msg.msg_id = imu_msg_id++;
			
			imu_msg.crc = 0;
			imu_msg.crc = cascaded_add( 
				( uint8_t* )&imu_msg.length, 
				( uint8_t* )&imu_msg.crc - ( uint8_t* )&imu_msg.length
				);
			
			memcpy( strble + i * sizeof( imu_msg_t ), ( uint8_t* )&imu_msg, sizeof( imu_msg_t ) );
		}
		
		cb( imuDataNumber * sizeof( imu_msg_t ), strble );
	}

//	for(u8 i = 0;i < 10; i++)
//	{
//		gyr_msg.raw_gyr_x[ i ] = imu9AxisData[i].raw_gyro_xyz[0];
//		gyr_msg.raw_gyr_y[ i ] = imu9AxisData[i].raw_gyro_xyz[1];
//		gyr_msg.raw_gyr_z[ i ] = imu9AxisData[i].raw_gyro_xyz[2];
//		gyr_msg.raw_acc_x[ i ] = imu9AxisData[i].raw_acc_xyz[0];
//		gyr_msg.raw_acc_y[ i ] = imu9AxisData[i].raw_acc_xyz[1];
//		gyr_msg.raw_acc_z[ i ] = imu9AxisData[i].raw_acc_xyz[2];
		// magnetDataLength = sprintf((char *)strble, "%0.3f %0.3f %0.3f %0.3f %0.3f %0.3f\r\n",
		// 								  imu9AxisData[i].raw_acc_xyz[0]/4096.0,imu9AxisData[i].raw_acc_xyz[1]/4096.0,imu9AxisData[i].raw_acc_xyz[2]/4096.0,
		// 								  imu9AxisData[i].raw_gyro_xyz[0]/32.768,imu9AxisData[i].raw_gyro_xyz[1]/32.768,imu9AxisData[i].raw_gyro_xyz[2]/32.768);
//		ble_or_uart_printf(strble, magnetDataLength);
//	}

//	gyr_msg.type = 0x37;
//	gyr_msg.status = 1;
//	gyr_msg.msg_id = 0;
//	
//	gyr_msg.crc = cascaded_add( 
//		( uint8_t* )&gyr_msg.length, 
//		( uint8_t* )&gyr_msg.crc - ( uint8_t* )&gyr_msg.length
//	 );

//	cb( sizeof( gyr_msg_t ), ( uint8_t* )&gyr_msg );
}

