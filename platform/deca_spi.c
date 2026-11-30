/*! ----------------------------------------------------------------------------
 * @file    deca_spi.c
 * @brief   SPI access functions
 *
 * @attention
 *
 * Copyright 2015 - 2021 (c) DecaWave Ltd, Dublin, Ireland.
 *
 * All rights reserved.
 *
 * @author DecaWave
 */

#include <deca_device_api.h>
#include <deca_spi.h>
#include <port.h>
#include "spi.h"
#include "nrf_drv_spi.h"

/****************************************************************************
 *
 *
 *                              DWxxx SPI section
 *
 *******************************************************************************/
/*! ------------------------------------------------------------------------------------------------------------------
 * Function: openspi()
 *
 * Low level abstract function to open and initialise access to the SPI device.
 * returns 0 for success, or -1 for error
 */
int openspi(/*SPI_TypeDef* SPIx*/)
{
    return 0;
} // end openspi()

/*! ------------------------------------------------------------------------------------------------------------------
 * Function: closespi()
 *
 * Low level abstract function to close the the SPI device.
 * returns 0 for success, or -1 for error
 */
int closespi(void)
{
    return 0;
} // end closespi()

/*! ------------------------------------------------------------------------------------------------------------------
 * Function: writetospiwithcrc()
 *
 * Low level abstract function to write to the SPI when SPI CRC mode is used
 * Takes two separate byte buffers for write header and write data, and a CRC8 byte which is written last
 * returns 0 for success, or -1 for error
 */
extern nrf_drv_spi_t spi2;  
unsigned char alignedBuffer[1024] = {0xff};
unsigned char data[1024];
int writetospiwithcrc(uint16_t headerLength, const uint8_t *headerBuffer, uint16_t bodyLength, const uint8_t *bodyBuffer, uint8_t crc8)
{
#ifdef DWT_ENABLE_CRC

    decaIrqStatus_t  stat ;
    int i,txCnt;
    u16 waitSPITxCnt =0;
    memcpy(alignedBuffer, headerBuffer, headerLength);
    memcpy(alignedBuffer + headerLength, bodyBuffer, bodyLength);
    alignedBuffer[headerLength + bodyLength] = crc8;
    stat = decamutexon() ;
    DW_CSN_L;
	//nrf_drv_spi_transfer(&spi2, alignedBuffer, headerLength + bodyLength + 1, NULL, 0);
	nrf_spim3_transfer(UWB_SS_PIN,alignedBuffer, headerLength + bodyLength + 1, NULL, 0);
	DW_CSN_H;
    decamutexoff(stat) ;
	
#endif //DWT_ENABLE_CRC
    return 0;
} // end writetospiwithcrc()

/*! ------------------------------------------------------------------------------------------------------------------
 * Function: writetospi()
 *
 * Low level abstract function to write to the SPI
 * Takes two separate byte buffers for write header and write data
 * returns 0 for success, or -1 for error
 */
int writetospi(uint16_t headerLength, const uint8_t *headerBuffer, uint16_t bodyLength, const uint8_t *bodyBuffer)
{
    decaIrqStatus_t  stat ;
    int i,txCnt;
    u16 waitSPITxCnt =0;
    memcpy(alignedBuffer, headerBuffer, headerLength);
    memcpy(alignedBuffer + headerLength, bodyBuffer, bodyLength);
    stat = decamutexon() ;
    DW_CSN_L;
	//nrf_drv_spi_transfer(&spi2, alignedBuffer, headerLength + bodyLength, NULL, 0);
	nrf_spim3_transfer(UWB_SS_PIN,alignedBuffer, headerLength + bodyLength, NULL, 0);
	DW_CSN_H;
    decamutexoff(stat) ;
    return 0;
} // end writetospi()

/*! ------------------------------------------------------------------------------------------------------------------
 * @fn spi_cs_low_delay()
 *
 * @brief This function sets the CS to '0' for ms delay and than raises it up
 *
 * input parameters:
 * @param ms_delay - The delay for CS to be in '0' state
 *
 * no return value
 */
uint16_t spi_cs_low_delay(uint16_t delay_ms)
{
    /* Blocking: Check whether previous transfer has been finished */

    /* Process Locked */
    DW_CSN_L;  /**< Put chip select line low */
    Sleep(delay_ms);
    DW_CSN_H; /**< Put chip select line high */
    /* Process Unlocked */

    return 0;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * Function: readfromspi()
 *
 * Low level abstract function to read from the SPI
 * Takes two separate byte buffers for write header and read data
 * returns the offset into read buffer where first byte of read data may be found,
 * or returns -1 if there was an error
 */
//#pragma GCC optimize ("O3")
int readfromspi(uint16_t headerLength, uint8_t *headerBuffer, uint16_t readlength, uint8_t *readBuffer)
{

	decaIrqStatus_t  stat ;
	int i,txCnt;

	memcpy(alignedBuffer, headerBuffer, headerLength);

	stat = decamutexon() ;	
//	__ASM("CPSID  I");
	DW_CSN_L;

//	nrf_drv_spi_transfer(&spi2, alignedBuffer, headerLength+readlength, data, headerLength+readlength);
//	spim_xfer(&driver_spim3, alignedBuffer, headerLength+readlength, data, headerLength+readlength);
	nrf_spim3_transfer(UWB_SS_PIN,alignedBuffer, headerLength, readBuffer, readlength);
	DW_CSN_H;	
//	memcpy(readBuffer, data + headerLength, readlength);
	decamutexoff(stat) ;
//	__ASM("CPSIE  I");
    return 0;
} // end readfromspi()

/****************************************************************************
 *
 *                              END OF DW3xxx SPI section
 *
 *******************************************************************************/
