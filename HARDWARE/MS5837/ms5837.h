#ifndef __MS5837_H
#define __MS5837_H
#include "nrf_drv_spi.h"

#define MS5837_I2C_ADDRESS     0x76
#define COMMAND_RESET		0x1E
#define COMMAND_ADC_READ	0x00

#define COMMAND_D1_1	0x40
#define COMMAND_D1_2	0x42
#define COMMAND_D1_3	0x44
#define COMMAND_D1_4	0x46
#define COMMAND_D1_5	0x48
#define COMMAND_D1_6	0x4A

#define COMMAND_D2_1	0x50	
#define COMMAND_D2_2	0x52
#define COMMAND_D2_3	0x54
#define COMMAND_D2_4	0x56
#define COMMAND_D2_5	0x58
#define COMMAND_D2_6	0x5A
#define COMMAND_PROM_READ	0xA0

typedef enum EMS5837Model
{
	MS5837_30BA = 0, // uint8_t
	MS5837_02BA = 1, // uint8_t
}MS5837Model;

typedef struct MS5837Device
{
	MS5837Model model;	
	float fluidDensity;

	uint16_t calibData[8];
	
	uint32_t D1;
	uint32_t D2;
	int32_t  TEMP;
	int32_t  P;	
	
}MS5837Device;
extern MS5837Device ms583730ba_sensor;
void WriteCommandToMs5837(uint8_t command);
void user_init_ms5837(void);
void GetConversionValue(float *pPres,float *pTemp,uint16_t *caliPara,uint16_t *semaphore);
float MS5837ReadData( void );
#endif

