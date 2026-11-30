#include "ms5837.h"

#include "twi_user.h"
#include "exti.h"
static void MS5837Calculate( struct MS5837Device* dev );
MS5837Device ms583730ba_sensor;
static const float Pa   = 10.0f;
static const float bar  = 0.001f;
static const float mbar = 1.0f;

static uint16_t to_uint16( uint8_t bytes[] )
{
	return (uint16_t)( (bytes[0] << 8) | bytes[1] );
}

static uint32_t to_uint32( uint8_t bytes[] )
{
	return (uint32_t)( (bytes[0] << 16) | (bytes[1] << 8) | bytes[2] );
}

static uint8_t crc4( uint16_t n_prom[] )
{
	uint16_t n_rem = 0;

	n_prom[0] = ((n_prom[0]) & 0x0FFF);
	n_prom[7] = 0;

	for ( uint8_t i = 0; i < 16; i++ )
	{
		if ( i%2 == 1 )
		{
			n_rem ^= (uint16_t)((n_prom[i>>1]) & 0x00FF);
		}
		else
		{
			n_rem ^= (uint16_t)(n_prom[i>>1] >> 8);
		}
		for ( uint8_t n_bit = 8 ; n_bit > 0 ; n_bit-- )
		{
			if ( n_rem & 0x8000 )
			{
				n_rem = (n_rem << 1) ^ 0x3000;
			}
			else
			{
				n_rem = (n_rem << 1);
			}
		}
	}
	
	n_rem = ((n_rem >> 12) & 0x000F);

	return n_rem ^ 0x00;
}

/*复位MS5837操作*/

void WriteCommandToMs5837(uint8_t command)
{
	uint8_t nullBuffer[2];
	drv_i2c_write(MS5837_I2C_ADDRESS, command, nullBuffer, 0);
}

/*C1压力灵敏度*/
/*C2压力补偿值*/
/*C3压力灵敏度温度系数*/
/*C4压力补偿温度系数*/
/*C5参考温度*/
/*C6温度传感器温度系数*/
/*
	读取校正值
*/
void GetCalibrationData(struct MS5837Device* dev)
{
	u8 daf[2] ={0};
	u16 data16bit[7] = {0};	
	for(u8 i=0; i < 7; i++)
	{
		drv_i2c_read(MS5837_I2C_ADDRESS, COMMAND_PROM_READ+i*2, daf, 2); // (uint8_t *)&caliPara[i]
		dev->calibData[i] = to_uint16(daf);
	}
	// Verify data with CRC
	uint8_t crcRead = dev->calibData[0] >> 12;
	uint8_t crcCalculated =  crc4( dev->calibData );
	if ( crcCalculated == crcRead && dev->calibData[0] != 0)
	{
		tag_status.AIR_PRESSURE = 1;
		printf("MS5837 OK\r\n");
	}
	else
	{
		tag_status.AIR_PRESSURE = 0;
		printf("MS5837 ERROR\r\n");
	}

}
u8 MS5837Read( struct MS5837Device* dev )
{
	uint8_t cmd;
	uint8_t buffer[3]={0};
	
	// Request D1 conversion
	read_ad_conversion(COMMAND_D1_5,buffer);
	
	dev->D1 = to_uint32( buffer );
	
	read_ad_conversion(COMMAND_D2_4,buffer);
	
	dev->D2 = to_uint32( buffer );

	MS5837Calculate( dev );
	
	return 0;
}
float MS5837Pressure( struct MS5837Device* dev, float conversion )
{
	return dev->P * conversion;
}

float MS5837Temperature( struct MS5837Device* dev )
{
	return dev->TEMP / 100.0f;
}

float MS5837Depth( struct MS5837Device* dev )
{
	return ( MS5837Pressure( dev, Pa ) - .101300 ) / ( dev->fluidDensity * 9.80665 );
}

float MS5837Altitude( struct MS5837Device* dev )
{
	return ( 1 - pow( ( MS5837Pressure( dev, mbar ) / 1013.25), .190284 ) ) * 145366.45 * .3048;
}

float MS5837ReadData( void )
{
	u8 strLCD[50] = {0};
	MS5837Read(&ms583730ba_sensor);
	float pressure = MS5837Pressure( &ms583730ba_sensor, Pa );
	float temperature = MS5837Temperature( &ms583730ba_sensor );
	sensorData.AirPressure = pressure/10;
	sensorData.temperatureNow = temperature;
	return temperature;
//	u8 magnetDataLength,strble[60];
//	magnetDataLength = sprintf(strble, "air %f\r\n",pressure);
//	ble_or_uart_printf(strble, magnetDataLength);
	
}

float MS5837ReadData_tmp( void )
{
	u8 strLCD[50] = {0};
	MS5837Read(&ms583730ba_sensor);
	float pressure = MS5837Pressure( &ms583730ba_sensor, Pa );
	float temperature = MS5837Temperature( &ms583730ba_sensor );
	return temperature;
}

void user_init_ms5837(void)
{
	uint16_t caliParaT[6],semaphore = 0;
	float Pressure,Temperature;
	ms583730ba_sensor.model = MS5837_02BA;
	WriteCommandToMs5837(COMMAND_RESET);
	nrf_delay_ms(20);
	GetCalibrationData(&ms583730ba_sensor);
//	MS5837ReadData();
	
}


static void MS5837Calculate( struct MS5837Device* dev )
{
	// Given C1-C6 and D1, D2, calculated TEMP and P
	// Do conversion first and then second order temp compensation	
	int32_t dT 		= 0;
	int64_t SENS 	= 0;
	int64_t OFF 	= 0;
	int32_t SENSi = 0;
	int32_t OFFi 	= 0;  
	int32_t Ti 		= 0;    
	int64_t OFF2 	= 0;
	int64_t SENS2 = 0;
	
	// Terms called
	dT = dev->D2 - (uint32_t)(dev->calibData[5]) * 256l;
	if ( dev->model == MS5837_02BA )
	{
		SENS = (int64_t)(dev->calibData[1]) * 65536l + ( (int64_t)(dev->calibData[3]) * dT ) / 128l;
		OFF = (int64_t)(dev->calibData[2]) * 131072l + ( (int64_t)(dev->calibData[4]) * dT ) / 64l;
		dev->P = ( dev->D1 * SENS/(2097152l) - OFF ) / (32768l);
	}
	else
	{
		SENS = (int64_t)(dev->calibData[1]) * 32768l + ( (int64_t)(dev->calibData[3]) * dT ) / 256l;
		OFF = (int64_t)(dev->calibData[2]) * 65536l + ( (int64_t)(dev->calibData[4]) * dT ) / 128l;
		dev->P = ( dev->D1 * SENS / (2097152l)-OFF ) / (8192l);
	}
	
	// Temp conversion
	dev->TEMP = 2000l + (int64_t)(dT) * dev->calibData[6] / 8388608LL;
	
	//Second order compensation
	if ( dev->model == MS5837_02BA )
	{
		if ( (dev->TEMP / 100) < 20 )
		{
			//Low temp
			Ti = ( 11*(int64_t)(dT) * (int64_t)(dT) ) / (34359738368LL);
			OFFi = ( 31 * ( dev->TEMP-2000 ) * ( dev->TEMP-2000 ) ) / 8;
			SENSi = ( 63 * ( dev->TEMP-2000 ) * ( dev->TEMP-2000 ) ) / 32;
		}
	}
	else
	{
		if ( (dev->TEMP / 100) < 20 )
		{
			//Low temp
			Ti = ( 3 * (int64_t)(dT) * (int64_t)(dT) ) / (8589934592LL);
			OFFi = ( 3 * ( dev->TEMP - 2000 ) * ( dev->TEMP - 2000 ) ) / 2;
			SENSi = ( 5 * ( dev->TEMP - 2000 ) * ( dev->TEMP - 2000 ) ) / 8;
			
			if ( (dev->TEMP / 100) < -15 )
			{
				//Very low temp
				OFFi = OFFi + 7 * ( dev->TEMP + 1500l ) * ( dev->TEMP + 1500l );
				SENSi = SENSi + 4 * ( dev->TEMP + 1500l ) * ( dev->TEMP + 1500l );
			}
		}
		else if ( ( dev->TEMP / 100 ) >= 20 )
		{
			//High temp
			Ti = 2 * ( dT * dT ) / (137438953472LL);
			OFFi = ( 1 * ( dev->TEMP - 2000) * ( dev->TEMP - 2000 ) ) / 16;
			SENSi = 0;
		}
	}
	
	OFF2 = OFF-OFFi;           //Calculate pressure and temp second order
	SENS2 = SENS-SENSi;
	
	if ( dev->model == MS5837_02BA )
	{
		dev->TEMP = (dev->TEMP-Ti);
		dev->P = ( ( ( dev->D1 * SENS2 ) / 2097152l - OFF2 ) / 32768l ) / 10;
	}
	else
	{
		dev->TEMP = (dev->TEMP-Ti);
		dev->P = ( ( ( dev->D1 * SENS2 ) / 2097152l - OFF2 ) / 8192l ) / 10;
	}
}

