/*! ----------------------------------------------------------------------------
 * @file	deca_spi.c
 * @brief	SPI access functions
 *
 * @attention
 *
 * Copyright 2015 (c) DecaWave Ltd, Dublin, Ireland.
 *
 * All rights reserved.
 *
 * @author DecaWave
 */

#include "deca_spi.h"
#include "deca_device_api.h"
#include "port.h"
#include "spi.h"
#include "nrf_drv_spi.h"


/*! ------------------------------------------------------------------------------------------------------------------
 * Function: writetospi()
 *
 * Low level abstract function to write to the SPI
 * Takes two separate byte buffers for write header and write data
 * returns 0 for success, or -1 for error
 */
extern nrf_drv_spi_t spi2;  
uint8_t alignedBuffer[1024] = {0xff};
uint8_t data[1024];
u8 SPITimeOutFlag =0;
int writetospi_serial(uint16 headerLength, const uint8 *headerBuffer, uint32 bodyLength, const uint8 *bodyBuffer)
{
	decaIrqStatus_t  stat ;
	int i,txCnt;
	u16 waitSPITxCnt =0;
  memcpy(alignedBuffer, headerBuffer, headerLength);
  memcpy(alignedBuffer+headerLength, bodyBuffer, bodyLength);
  stat = decamutexon() ;
	
	DW_CSN_L;
	nrf_drv_spi_transfer(&spi2, alignedBuffer, headerLength+bodyLength, NULL, 0);

	DW_CSN_H;	

  decamutexoff(stat) ;
	return 0;
} // end writetospi()


/*! ------------------------------------------------------------------------------------------------------------------
 * Function: readfromspi()
 *
 * Low level abstract function to read from the SPI
 * Takes two separate byte buffers for write header and read data
 * returns the offset into read buffer where first byte of read data may be found,
 * or returns -1 if there was an error
 */
extern u8 ledFlag;
int readfromspi_serial(uint16 headerLength, const uint8 *headerBuffer, uint32 readlength, uint8 *readBuffer)
{
	decaIrqStatus_t  stat ;
	int i,txCnt;
	u16 waitSPITxCnt =0;
	memcpy(alignedBuffer, headerBuffer, headerLength);

	stat = decamutexon() ;	
	DW_CSN_L;

	nrf_drv_spi_transfer(&spi2, alignedBuffer, headerLength+readlength, data, headerLength+readlength);
	DW_CSN_H;	
	memcpy(readBuffer, data+headerLength, readlength);
	decamutexoff(stat) ;

	return 0;
} // end readfromspi()

