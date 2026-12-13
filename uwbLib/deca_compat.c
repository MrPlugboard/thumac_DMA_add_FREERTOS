/*
 * @file: deca_compat.c
 * @brief This file contains the code for the backward-compatibility with existing Decawave application examples
 *
 * @author Decawave
 *
 * @attention Copyright 2020 - 2021 (c) Decawave Ltd, Dublin, Ireland.
 *            All rights reserved.
 *
 *
 * Requirements to the Linker:
 * Symbols "__dw_drivers_start" and "__dw_drivers_end" require to be placed around the list of driver's structures.
 *
 * Linker example:
 * .text:
 * {
 *  . = ALIGN(4);
 *  __dw_drivers_start = .;
 *   KEEP(*(.dw_drivers))
 *   <add as many drivers as required>
 *  __dw_drivers_end = .;
 *  .....
 * }
 * Requirements to the application:
 * Call the dwt_probe() at the start of the application to select the correct driver.
 *
 */
#include "deca_device_api.h"
#include "deca_interface.h"

// Common to all Decawave chips ID address
#define DW3XXX_DEVICE_ID (0x0)

// DW-IC SPI CRC-8 polynomial
#define POLYNOMIAL 0x07 /* x^8 + x^2 + x^1 + x^0 */
#define TOPBIT     (1 << (8 - 1))

#ifdef DWT_ENABLE_CRC
// Static CRC-8 ATM implementation.
const uint8_t crcTable[256] = {
        0x00, 0x07, 0x0E, 0x09, 0x1C, 0x1B, 0x12, 0x15, 0x38, 0x3F, 0x36, 0x31, 0x24, 0x23, 0x2A, 0x2D,
        0x70, 0x77, 0x7E, 0x79, 0x6C, 0x6B, 0x62, 0x65, 0x48, 0x4F, 0x46, 0x41, 0x54, 0x53, 0x5A, 0x5D,
        0xE0, 0xE7, 0xEE, 0xE9, 0xFC, 0xFB, 0xF2, 0xF5, 0xD8, 0xDF, 0xD6, 0xD1, 0xC4, 0xC3, 0xCA, 0xCD,
        0x90, 0x97, 0x9E, 0x99, 0x8C, 0x8B, 0x82, 0x85, 0xA8, 0xAF, 0xA6, 0xA1, 0xB4, 0xB3, 0xBA, 0xBD,
        0xC7, 0xC0, 0xC9, 0xCE, 0xDB, 0xDC, 0xD5, 0xD2, 0xFF, 0xF8, 0xF1, 0xF6, 0xE3, 0xE4, 0xED, 0xEA,
        0xB7, 0xB0, 0xB9, 0xBE, 0xAB, 0xAC, 0xA5, 0xA2, 0x8F, 0x88, 0x81, 0x86, 0x93, 0x94, 0x9D, 0x9A,
        0x27, 0x20, 0x29, 0x2E, 0x3B, 0x3C, 0x35, 0x32, 0x1F, 0x18, 0x11, 0x16, 0x03, 0x04, 0x0D, 0x0A,
        0x57, 0x50, 0x59, 0x5E, 0x4B, 0x4C, 0x45, 0x42, 0x6F, 0x68, 0x61, 0x66, 0x73, 0x74, 0x7D, 0x7A,
        0x89, 0x8E, 0x87, 0x80, 0x95, 0x92, 0x9B, 0x9C, 0xB1, 0xB6, 0xBF, 0xB8, 0xAD, 0xAA, 0xA3, 0xA4,
        0xF9, 0xFE, 0xF7, 0xF0, 0xE5, 0xE2, 0xEB, 0xEC, 0xC1, 0xC6, 0xCF, 0xC8, 0xDD, 0xDA, 0xD3, 0xD4,
        0x69, 0x6E, 0x67, 0x60, 0x75, 0x72, 0x7B, 0x7C, 0x51, 0x56, 0x5F, 0x58, 0x4D, 0x4A, 0x43, 0x44,
        0x19, 0x1E, 0x17, 0x10, 0x05, 0x02, 0x0B, 0x0C, 0x21, 0x26, 0x2F, 0x28, 0x3D, 0x3A, 0x33, 0x34,
        0x4E, 0x49, 0x40, 0x47, 0x52, 0x55, 0x5C, 0x5B, 0x76, 0x71, 0x78, 0x7F, 0x6A, 0x6D, 0x64, 0x63,
        0x3E, 0x39, 0x30, 0x37, 0x22, 0x25, 0x2C, 0x2B, 0x06, 0x01, 0x08, 0x0F, 0x1A, 0x1D, 0x14, 0x13,
        0xAE, 0xA9, 0xA0, 0xA7, 0xB2, 0xB5, 0xBC, 0xBB, 0x96, 0x91, 0x98, 0x9F, 0x8A, 0x8D, 0x84, 0x83,
        0xDE, 0xD9, 0xD0, 0xD7, 0xC2, 0xC5, 0xCC, 0xCB, 0xE6, 0xE1, 0xE8, 0xEF, 0xFA, 0xFD, 0xF4, 0xF3
};
#endif //DWT_ENABLE_CRC

/* Use statically allocated struct: to make driver compatible with legacy implementations: 1chip<->1driver */
struct dwchip_s _dw;
struct dwt_spi_s _spi;
struct dwchip_s *dw = &_dw;


/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function selects the correct DecaDriver from the list
 *
 * input parameters
 *
 * output parameters
 *
 * returns ret - DWT_ERROR  if no driver found or DWT_SUCCESS if driver is found.
 */
int dwt_probe(void)
{
    int ret = DWT_ERROR;

    uint32_t devId;
    uint8_t buf[sizeof(uint32_t)];
    uint8_t addr;

    dw->SPI = &_spi;
    dw->SPI->readfromspi = readfromspi;
    dw->SPI->writetospi = writetospi;
    dw->SPI->writetospiwithcrc = writetospiwithcrc;

    // Device ID address is common in between all DW chips
    addr = DW3XXX_DEVICE_ID;

    dw->SPI->readfromspi(sizeof(uint8_t), &addr, sizeof(buf), buf);

    devId = buf[3] << 24 | buf[2] << 16 | buf[1] << 8 | buf[0];

//		extern uint32_t __dw_drivers_start;
//    extern uint32_t __dw_drivers_end;

//    struct dwt_driver_s *drv;
//		drv = (struct dwt_driver_s*)&__dw_drivers_start;
//		if ((devId & drv->devmatch) == (drv->devid & drv->devmatch))
    if (devId == 0xDECA0312)
    {
            dw->dwt_driver = (struct dwt_driver_s *)&dw3000_driver;
            ret = DWT_SUCCESS;
    }

    return (ret);
}

struct dwchip_s *dwt_update_dw(struct dwchip_s *new_dw)
{
    struct dwchip_s *old_dw = dw;
    dw = new_dw;
    return old_dw;
}

/* Wrappers for the backward compatibility: the same fn() names for all chips, assuming only 1 chip present in the "compatible" implementation */

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function returns the version of the API
 *
 * input parameters
 *
 * output parameters
 *
 * returns version (DW3xxx_DRIVER_VERSION)
 */
int32_t dwt_apiversion(void)
{
    return dw->dwt_driver->vernum;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function returns the driver version of the API
 *
 * input parameters
 *
 * output parameters
 *
 * returns version string
 */
char *dwt_version_string(void)
{
    return (char *)dw->dwt_driver->version;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function sets the local data structure pointer to point to the element in the local array as given by the index.
 *
 * input parameters
 * @param index    - selects the array element to point to. Must be within the array bounds, i.e. < DWT_NUM_DW_DEV
 *
 * output parameters
 *
 * returns DWT_SUCCESS for success, or DWT_ERROR for error
 */
int dwt_setlocaldataptr(unsigned int index)
{
    (void)index;
    return DWT_ERROR;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief Returns the PG delay value of the TX
 *
 * input parameters
 *
 * output parameters
 *
 * returns uint8_t
 */
uint8_t dwt_readpgdelay(void)
{
    uint8_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READPGDELAY, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to return the read V measured @ 3.0 V value recorded in OTP address 0x8 (VBAT_ADDRESS)
 *
 * NOTE: dwt_initialise() must be called prior to this function so that it can return a relevant value.
 *
 * input parameters
 *
 * output parameters
 *
 * returns the 8 bit V bat value as programmed in the factory
 */
uint8_t dwt_geticrefvolt(void)
{
    uint8_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_GETICREFVOLT, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to return the read T measured @ 22 C value recorded in OTP address 0x9 (VTEMP_ADDRESS)
 *
 * NOTE: dwt_initialise() must be called prior to this function so that it can return a relevant value.
 *
 * input parameters
 *
 * output parameters
 *
 * returns the 8 bit V temp value as programmed in the factory
 */
uint8_t dwt_geticreftemp(void)
{
    uint8_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_GETICREFTEMP, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to return the read part ID of the device
 *
 * NOTE: dwt_initialise() must be called prior to this function so that it can return a relevant value.
 *
 * input parameters
 *
 * output parameters
 *
 * returns the 32 bit part ID value as programmed in the factory
 */
uint32_t dwt_getpartid(void)
{
    uint32_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_GETPARTID, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to return the read lot ID of the device
 *
 * NOTE: dwt_initialise() must be called prior to this function so that it can return a relevant value.
 *
 * input parameters
 *
 * output parameters
 *
 * returns the 32 bit lot ID value as programmed in the factory
 */
uint32_t dwt_getlotid(void)
{
    uint32_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_GETLOTID, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to return the read device type and revision information of the DW UWB chip
 *
 * input parameters
 *
 * output parameters
 *
 * returns the silicon DevID
 */
uint32_t dwt_readdevid(void)
{
    uint32_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READ_REG, DW3XXX_DEVICE_ID, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to return the read OTP revision
 *
 * NOTE: dwt_initialise() must be called prior to this function so that it can return a relevant value.
 *
 * input parameters
 *
 * output parameters
 *
 * returns the read OTP revision value
 */
uint8_t dwt_otprevision(void)
{
    uint8_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_OTPREVISION, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function enables/disables the fine grain TX sequencing (enabled by default).
 *
 * input parameters
 * @param enable - 1 to enable fine grain TX sequencing, 0 to disable it.
 *
 * output parameters none
 *
 * no return value
 */
void dwt_setfinegraintxseq(int enable)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETFINEGRAINTXSEQ, enable, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to enable GPIO for external LNA or PA functionality - HW dependent, consult the DW3000 User Manual.
 *        This can also be used for debug as enabling TX and RX GPIOs is quite handy to monitor DW3000's activity.
 *
 * NOTE: Enabling PA functionality requires that fine grain TX sequencing is deactivated. This can be done using
 *       dwt_setfinegraintxseq().
 *
 * input parameters
 * @param lna_pa - bit field: bit 0 if set will enable LNA functionality,
 *                          : bit 1 if set will enable PA functionality,
 *                          : to disable LNA/PA set the bits to 0 (
 * output parameters
 *
 * no return value
 */
void dwt_setlnapamode(int lna_pa)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETLNAPAMODE, lna_pa, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to configure GPIO function
 *
 *
 * input parameters
 * @param mode - the GPIO function to set
 * @param mask - the GPIO to set, e.g. mask = 0x7, mode = 0x1 will set GPIO0 to LED control operation.
 *
 * output parameters
 *
 * no return value
 */
void dwt_setgpiomode(uint32_t mode, uint32_t mask)
{
    struct dwt_set_gpio_mode_s tmp = { mode, mask };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETGPIOMODE, 0, (void *)&tmp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to configure the GPIOs as inputs or outputs, default is input == 1
 *
 * input parameters
 * @param in_out - if corresponding GPIO bit is set to 1 then it is input, otherwise it is output
 *               - GPIO 0 = bit 0, GPIO 1 = bit 1 etc...
 *
 * output parameters
 *
 * no return value
 */
void dwt_setgpiodir(uint16_t in_out)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETGPIODIR, 0, (void *)&in_out);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to set output value on GPIOs that have been configured for output via dwt_setgpiodir() API
 *
 * input parameters
 * @param value - Logic value for GPIO.
 *
 * output parameters
 *
 * no return value
 */
void dwt_setgpiovalue(uint16_t value)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETGPIOVALUE, 0, (void *)&value);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the raw value of the GPIO pins.
 *        It is presumed that functions such as dwt_setgpiomode(), dwt_setgpiovalue() and dwt_setgpiodir() are called before this function.
 *
 * input parameters
 *
 * returns a uint16_t value that holds the value read on the GPIO pins.
 */
uint16_t dwt_readgpiovalue(void)
{
    uint16_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READGPIOVALUE, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function initialises the DW3xxx transceiver:
 * It performs the initially required device configurations and initializes
 * a static data belonging to the low-level driver.
 *
 * NOTES:
 * 1.this function needs to be run before dwt_configuresleep, also the SPI frequency has to be < 7MHz
 * 2.it also reads and applies LDO and BIAS tune and crystal trim values from OTP memory
 * 3.it is assumed this function is called after a reset or on power up of the DW3xxx transceiver
 *
 * input parameters
 * @param mode - mask which defines which OTP values to read.
 *
 * output parameters
 *
 * returns DWT_SUCCESS for success, or DWT_ERROR for error
 */
int dwt_initialise(int mode)
{
    return dw->dwt_driver->dwt_ops->compat.initialize(dw, mode);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function can place DW3000 into IDLE/IDLE_PLL or IDLE_RC mode when it is not actively in TX or RX.
 *
 * input parameters
 * @param state - DWT_DW_IDLE (1) to put DW3000 into IDLE/IDLE_PLL state; DWT_DW_INIT (0) to put DW3000 into INIT_RC state;
 *                DWT_DE_IDLE_RC (2) to put DW3000 into IDLE_RC state.
 *
 * output parameters none
 *
 * no return value
 */
void dwt_setdwstate(int state)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETDWSTATE, state, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to enable GPIO clocks. The clocks are needed to ensure correct GPIO operation
 *
 * input parameters
 *
 * output parameters
 *
 * no return value
 */
void dwt_enablegpioclocks(void)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_ENABLEGPIOCLOCKS, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function needs to be called after device is woken up from DEEPSLEEP/SLEEP state, to restore the
 * configuration which has not been automatically restored from AON
 *
 * input parameters
 *
 * return DWT_SUCCESS
 */
void dwt_restoreconfig(void)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_RESTORECONFIG, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function configures STS mode: e.g. DWT_STS_MODE_OFF, DWT_STS_MODE_1 etc
 * The dwt_configure should be called prior to this to configure other parameters
 *
 * input parameters
 * @param stsMode    -   e.g. DWT_STS_MODE_OFF, DWT_STS_MODE_1 etc.
 *
 * return DWT_SUCCESS
 */
void dwt_configurestsmode(uint8_t stsMode)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGURESTSMODE, 0, (void *)&stsMode);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function provides the main API for the configuration of the
 * DW3000 and this low-level driver.  The input is a pointer to the data structure
 * of type dwt_config_t that holds all the configurable items.
 * The dwt_config_t structure shows which ones are supported
 *
 * input parameters
 * @param config    -   pointer to the configuration structure, which contains the device configuration data.
 *
 * output parameters
 *
 * return DWT_SUCCESS or DWT_ERROR (e.g. when PLL CAL fails / PLL fails to lock)
 */
int dwt_configure(dwt_config_t *config)
{
    return dw->dwt_driver->dwt_ops->compat.configure(dw, config);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function provides the API for the configuration of the TX spectrum
 * including the power and pulse generator delay. The input is a pointer to the data structure
 * of type dwt_txconfig_t that holds all the configurable items.
 *
 * input parameters
 * @param config    -   pointer to the txrf configuration structure, which contains the tx rf config data
 *
 * output parameters
 *
 * no return value
 */
void dwt_configuretxrf(dwt_txconfig_t *config)
{
    dw->dwt_driver->dwt_ops->compat.configure_tx_rf(dw, config);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function re-loads the STS AES initial value
 *
 * input parameters
 *
 * output parameters
 *
 * no return value
 */
void dwt_configurestsloadiv(void)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGURESTSLOADIV, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function sets the default values of the lookup tables depending on the channel selected.
 *
 * input parameters
 * @param[in] channel - Channel that the device will be transmitting/receiving on.
 *
 * no return value
 */
void dwt_configmrxlut(int channel)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGMRXLUT, channel, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function configures the STS AES 128 bit key value.
 * the default value is [31:00]c9a375fa,
 *                      [63:32]8df43a20,
 *                      [95:64]b5e5a4ed,
 *                     [127:96]0738123b
 *
 * input parameters
 * @param pStsKey - the pointer to the structure of dwt_sts_cp_key_t type, which holds the AES128 key value to generate STS
 *
 * output parameters
 *
 * no return value
 */
void dwt_configurestskey(dwt_sts_cp_key_t *pStsKey)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGURESTSKEY, 0, pStsKey);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function configures the STS AES 128 bit initial value, the default value is 1, i.e. DW3000 reset value is 1.
 *
 * input parameters
 * @param pStsIv - the pointer to the structure of dwt_sts_cp_iv_t type, which holds the IV value to generate STS
 *
 * output parameters
 *
 * no return value
 */
void dwt_configurestsiv(dwt_sts_cp_iv_t *pStsIv)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGURESTSIV, 0, pStsIv);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This API function writes the antenna delay (in time units) to RX registers
 *
 * input parameters:
 * @param rxDelay - this is the total (RX) antenna delay value, which
 *                          will be programmed into the RX register
 *
 * output parameters
 *
 * no return value
 */
void dwt_setrxantennadelay(uint16_t antennaDly)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETRXANTENNADELAY, 0, (void *)&antennaDly);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This API function writes the antenna delay (in time units) to TX registers
 *
 * input parameters:
 * @param txDelay - this is the total (TX) antenna delay value, which
 *                          will be programmed into the TX delay register
 *
 * output parameters
 *
 * no return value
 */
void dwt_settxantennadelay(uint16_t antennaDly)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETTXANTENNADELAY, 0, (void *)&antennaDly);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This API function writes the supplied TX data into the DW3000's
 * TX buffer.  The input parameters are the data length in bytes and a pointer
 * to those data bytes.
 *
 * input parameters
 * @param txDataLength   - This is the total length of data (in bytes) to write to the tx buffer.
 *                         Note: the size of tx buffer is 1024 bytes.
 *                         The standard PHR mode allows to transmit frames of up to 127 bytes (including 2 byte CRC)
 *                         The extended PHR mode allows to transmit frames of up to 1023 bytes (including 2 byte CRC)
 *                         if > 127 is programmed, DWT_PHRMODE_EXT needs to be set in the phrMode configuration
 *                         see dwt_configure function
 * @param txDataBytes    - Pointer to the user's buffer containing the data to send.
 * @param txBufferOffset - This specifies an offset in the DW IC's TX Buffer at which to start writing data.
 *
 * output parameters
 *
 * returns DWT_SUCCESS for success, or DWT_ERROR for error
 */
int dwt_writetxdata(uint16_t txDataLength, uint8_t *txDataBytes, uint16_t txBufferOffset)
{
    return dw->dwt_driver->dwt_ops->compat.write_tx_data(dw, txDataLength, txDataBytes, txBufferOffset);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This API function configures the TX frame control register before the transmission of a frame
 *
 * input parameters:
 * @param txFrameLength - this is the length of TX message (including the 2 byte CRC) - max is 1023
 *                              NOTE: standard PHR mode allows up to 127 bytes
 *                              if > 127 is programmed, DWT_PHRMODE_EXT needs to be set in the phrMode configuration
 *                              see dwt_configure function
 * @param txBufferOffset - the offset in the tx buffer to start writing the data
 * @param ranging - 1 if this is a ranging frame, else 0
 *
 * output parameters
 *
 * no return value
 */
void dwt_writetxfctrl(uint16_t txFrameLength, uint16_t txBufferOffset, uint8_t ranging)
{
    dw->dwt_driver->dwt_ops->compat.write_tx_fctrl(dw, txFrameLength, txBufferOffset, ranging);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This API function is used to configure frame preamble length, the frame premable length can be
 * configured in steps of 8, from 16 to 2048 symbols. If a non-zero value is configured, then the TXPSR_PE setting is ignored.
 *
 * input parameters:
 * @param preambleLength - sets the length of the preamble, value of 0 disables this setting and the length of the
 *                         frame will be dependent on the TXPSR_PE setting as configured by dwt_configure function
 *
 * output parameters
 *
 * no return value
 */
void dwt_setplenfine(uint8_t preambleLength)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETPLENFINE, 0, (void *)&preambleLength);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This call initiates the transmission, input parameter indicates which TX mode is used see below
 *
 * input parameters:
 * @param mode - if mode = DWT_START_TX_IMMEDIATE - immediate TX (no response expected)
 *               if mode = DWT_START_TX_DELAYED   - delayed TX (no response expected) at specified time (time in DX_TIME register)
 *               if mode = DWT_START_TX_DLY_REF   - delayed TX (no response expected) at specified time
 *                                                  (time in DREF_TIME register + any time in DX_TIME register)
 *               if mode = DWT_START_TX_DLY_RS    - delayed TX (no response expected) at specified time
 *                                                  (time in RX_TIME_0 register + any time in DX_TIME register)
 *               if mode = DWT_START_TX_DLY_TS    - delayed TX (no response expected) at specified time
 *                                                  (time in TX_TIME_LO register + any time in DX_TIME register)
 *               if mode = DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED - immediate TX (response expected,
 *                                                                          so the receiver will be automatically
 *                                                                          turned on after TX is done)
 *               if mode = DWT_START_TX_DELAYED | DWT_RESPONSE_EXPECTED - delayed TX (response expected,
 *                                                                        so the receiver will be automatically
 *                                                                        turned on after TX is done)
 *               if mode = DWT_START_TX_CCA        - Send the frame if no preamble detected within PTO time
 *               if mode = DWT_START_TX_CCA  | DWT_RESPONSE_EXPECTED - Send the frame if no preamble detected
 *                                                                     within PTO time and then enable RX output parameters
 *
 * returns DWT_SUCCESS for success, or DWT_ERROR for error (e.g. a delayed transmission will be cancelled if the delayed time has passed)
 */
int dwt_starttx(uint8_t mode)
{
    return dw->dwt_driver->dwt_ops->ioctl(dw, DWT_STARTTX, 0, (void *)&mode);
}

int dwt_starttx_with_status(uint8_t mode, dwt_tx_start_status_t *status)
{
    return dw->dwt_driver->dwt_ops->ioctl(dw, DWT_STARTTX_WITH_STATUS, mode, status);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This API function configures the reference time used for relative timing of delayed sending and reception.
 * The value is at a 8ns resolution.
 *
 * input parameters
 * @param reftime - the reference time (which together with DX_TIME or TX timestamp or RX timestamp time is used to define a
 * transmission time or delayed RX on time)
 *
 * output parameters none
 *
 * no return value
 */
void dwt_setreferencetrxtime(uint32_t reftime)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETREFERENCETRXTIME, 0, (void *)&reftime);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This API function configures the delayed transmit time or the delayed RX on time
 *
 * input parameters
 * @param starttime - the TX/RX start time (the 32 bits should be the high 32 bits of the system time at which to send the message,
 * or at which to turn on the receiver)
 *
 * output parameters none
 *
 * no return value
 */
void dwt_setdelayedtrxtime(uint32_t starttime)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETDELAYEDTRXTIME, 0, (void *)&starttime);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the DGC_DECISION index when RX_TUNING is enabled, this value is used to adjust the
 *        RX level and FP level estimation
 *
 * input parameters
 *
 * output parameters - the index value to be used in RX level and FP level formulas
 *
 * no return value
 */
uint8_t dwt_get_dgcdecision(void)
{
    uint8_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_GETDGCDECISION, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the TX timestamp (adjusted with the programmed antenna delay)
 *
 * input parameters
 * @param timestamp - a pointer to a 5-byte buffer which will store the read TX timestamp time
 *
 * output parameters - the timestamp buffer will contain the value after the function call
 *
 * no return value
 */
void dwt_readtxtimestamp(uint8_t *timestamp)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READTXTIMESTAMP, 0, (void *)timestamp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the high 32-bits of the TX timestamp (adjusted with the programmed antenna delay)
 *
 * input parameters
 *
 * output parameters
 *
 * returns high 32-bits of TX timestamp
 */
uint32_t dwt_readtxtimestamphi32(void)
{
    uint32_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READTXTIMESTAMPHI32, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the low 32-bits of the TX timestamp (adjusted with the programmed antenna delay)
 *
 * input parameters
 *
 * output parameters
 *
 * returns low 32-bits of TX timestamp
 */
uint32_t dwt_readtxtimestamplo32(void)
{
    uint32_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READTXTIMESTAMPLO32, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the PDOA result, it is the phase difference between either the Ipatov and STS POA, or
 * the two STS POAs, depending on the PDOA mode of operation. (POA - Phase Of Arrival)
 *
 * NOTE: To convert to degrees: float pdoa_deg = ((float)pdoa / (1 << 11)) * 180 / M_PI
 *
 * input parameters
 *
 * output parameters - the PDOA result (signed in [1:-11] radian units)
 *
 * no return value
 */
int16_t dwt_readpdoa(void)
{
    int16_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READPDOA, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function is used to read the TDOA (Time Difference On Arrival). The TDOA value that is read from the
 * register is 41-bits in length. However, 6 bytes (or 48 bits) are read from the register. The remaining 7 bits at
 * the 'top' of the 6 bytes that are not part of the TDOA value should be set to zero and should not interfere with
 * rest of the 41-bit value. However, there is no harm in masking the returned value.
 *
 * input parameters
 *
 * output parameters
 * @param tdoa: time difference on arrival - buffer of 6 bytes that will be filled with TDOA value by calling this function
 *
 * no return value
 */
void dwt_readtdoa(uint8_t *tdoa)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READTDOA, 0, (void *)tdoa);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the RX timestamp (adjusted time of arrival)
 *
 * input parameters
 * @param timestamp - a pointer to a 5-byte buffer which will store the read RX timestamp time
 *
 * output parameters - the timestamp buffer will contain the value after the function call
 *
 * no return value
 */
void dwt_readrxtimestamp(uint8_t *timestamp)
{
    dw->dwt_driver->dwt_ops->compat.read_rx_timestamp(dw, timestamp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the RX timestamp (unadjusted time of arrival)
 *
 * input parameters
 * @param timestamp - a pointer to a 5-byte buffer which will store the read RX timestamp time
 *
 * output parameters - the timestamp buffer will contain the value after the function call
 *
 * no return value
 */
void dwt_readrxtimestampunadj(uint8_t *timestamp)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READRXTIMESTAMPUNADJ, 0, (void *)timestamp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the RX timestamp (adjusted time of arrival) w.r.t. Ipatov CIR
 *
 * input parameters
 * @param timestamp - a pointer to a 5-byte buffer which will store the read RX timestamp time
 *
 * output parameters - the timestamp buffer will contain the value after the function call
 *
 * no return value
 */
void dwt_readrxtimestamp_ipatov(uint8_t *timestamp)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READRXTIMESTAMP_IPATOV, 0, (void *)timestamp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the RX timestamp (adjusted time of arrival) w.r.t. STS CIR
 *
 * input parameters
 * @param timestamp - a pointer to a 5-byte buffer which will store the read RX timestamp time
 *
 * output parameters - the timestamp buffer will contain the value after the function call
 *
 * no return value
 */
void dwt_readrxtimestamp_sts(uint8_t *timestamp)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READRXTIMESTAMP_STS, 0, (void *)timestamp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the high 32-bits of the RX timestamp (adjusted with the programmed antenna delay)
 *
 * input parameters
 *
 * output parameters
 *
 * returns high 32-bits of RX timestamp
 */
uint32_t dwt_readrxtimestamphi32(void)
{
    uint32_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READRXTIMESTAMPHI32, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the low 32-bits of the RX timestamp (adjusted with the programmed antenna delay)
 *
 * input parameters
 *
 * output parameters
 *
 * returns low 32-bits of RX timestamp
 */
uint32_t dwt_readrxtimestamplo32(void)
{
    uint32_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READRXTIMESTAMPLO32, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the high 32-bits of the system time
 *
 * input parameters
 *
 * output parameters
 *
 * returns high 32-bits of system time timestamp
 */
uint32_t dwt_readsystimestamphi32(void)
{
    uint32_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READSYSTIMESTAMPHI32, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the system time
 *
 * input parameters
 * @param timestamp - a pointer to a 4-byte buffer which will store the read system time
 *
 * output parameters
 * @param timestamp - the timestamp buffer will contain the value after the function call
 *
 * no return value
 */
void dwt_readsystime(uint8_t *timestamp)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READSYSTIME, 0, (void *)timestamp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to turn off the transceiver
 *
 * input parameters
 *
 * output parameters
 *
 * no return value
 */
void dwt_forcetrxoff(void)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_FORCETRXOFF, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This call turns on the receiver, can be immediate or delayed (depending on the mode parameter). In the case of a
 * "late" error the receiver will only be turned on if the DWT_IDLE_ON_DLY_ERR is not set.
 * The receiver will stay turned on, listening to any messages until
 * it either receives a good frame, an error (CRC, PHY header, Reed Solomon) or  it times out (SFD, Preamble or Frame).
 *
 * input parameters
 * @param mode - this can be one of the following allowed values:
 *
 * DWT_START_RX_IMMEDIATE      0x00    Enable the receiver immediately
 * DWT_START_RX_DELAYED        0x01    Set up delayed RX, if "late" error triggers, then the RX will be enabled immediately
 * DWT_IDLE_ON_DLY_ERR         0x02    If delayed RX failed due to "late" error then if this
                                       flag is set the RX will not be re-enabled immediately, and device will be in IDLE when function exits
 * DWT_START_RX_DLY_REF        0x04    Enable the receiver at specified time (time in DREF_TIME register + any time in DX_TIME register)
 * DWT_START_RX_DLY_RS         0x08    Enable the receiver at specified time (time in RX_TIME_0 register + any time in DX_TIME register)
 * DWT_START_RX_DLY_TS         0x10    Enable the receiver at specified time (time in TX_TIME_LO register + any time in DX_TIME register)

 * e.g.
 * (DWT_START_RX_DELAYED | DWT_IDLE_ON_DLY_ERR) 0x03 used to disable re-enabling of receiver if delayed RX failed due to "late" error
 *
 * returns DWT_SUCCESS for success, or DWT_ERROR for error (e.g. a delayed receive enable will be too far in the future if delayed time has passed)
 */
int dwt_rxenable(int mode)
{
    return dw->dwt_driver->dwt_ops->compat.rx_enable(dw, mode);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief enable/disable and configure SNIFF mode.
 *
 * SNIFF mode is a low-power reception mode where the receiver is sequenced on and off instead of being on all the time.
 * The time spent in each state (on/off) is specified through the parameters below.
 * See DW3000 User Manual section 4.5 "Low-Power SNIFF mode" for more details.
 *
 * input parameters:
 * @param enable - 1 to enable SNIFF mode, 0 to disable. When 0, all other parameters are not taken into account.
 * @param timeOn - duration of receiver ON phase, expressed in multiples of PAC size. The counter automatically adds 1 PAC
 *                 size to the value set. Min value that can be set is 1 (i.e. an ON time of 2 PAC size), max value is 15.
 * @param timeOff - duration of receiver OFF phase, expressed in multiples of 128/125 �s (~1 �s). Max value is 255.
 *
 * output parameters
 *
 * no return value
 */
void dwt_setsniffmode(int enable, uint8_t timeOn, uint8_t timeOff)
{
    struct dwt_set_sniff_mode_s tmp = { enable, timeOn, timeOff };

    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETSNIFFMODE, 0, (void *)&tmp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This call enables the double receive buffer mode
 *
 * input parameters
 * @param dbl_buff_state - enum variable for enabling/disabling double buffering mode
 * @param dbl_buff_mode - enum variable for Receiver Auto-Re-enable
 *
 * output parameters
 *
 * no return value
 */
void dwt_setdblrxbuffmode(dwt_dbl_buff_state_e dbl_buff_state, dwt_dbl_buff_mode_e dbl_buff_mode)
{
    struct dwt_set_dbl_rx_buff_mode_s tmp = { dbl_buff_state, dbl_buff_mode };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETDBLRXBUFFMODE, 0, (void *)&tmp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This call signal to the chip that the specific RX buff is free for fill
 *
 * input parameters
 * @param None
 *
 * output parameters
 *
 * no return value
 */
void dwt_signal_rx_buff_free(void)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SIGNALRXBUFFFREE, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This call enables RX timeout (SY_STAT_RFTO event)
 *
 * input parameters
 * @param time - how long the receiver remains on from the RX enable command
 *               The time parameter used here is in 1.0256 us (512/499.2MHz) units
 *               If set to 0 the timeout is disabled.
 *
 * output parameters
 *
 * no return value
 */
void dwt_setrxtimeout(uint32_t time)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETRXTIMEOUT, 0, (void *)&time);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This call enables preamble timeout (SY_STAT_RXPTO event)
 *
 * input parameters
 * @param  timeout - Preamble detection timeout, expressed in multiples of PAC size. The counter automatically adds 1 PAC
 *                   size to the value set. Min value that can be set is 1 (i.e. a timeout of 2 PAC size).
 *
 * output parameters
 *
 * no return value
 */
void dwt_setpreambledetecttimeout(uint16_t timeout)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETPREAMBLEDETECTTIMEOUT, 0, (void *)&timeout);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief calibrates the local oscillator as its frequency can vary between 15 and 34kHz depending on temp and voltage
 *
 * NOTE: this function needs to be run before dwt_configuresleepcnt, so that we know what the counter units are
 *
 * input parameters
 *
 * output parameters
 *
 * returns the number of XTAL cycles per low-power oscillator cycle. LP OSC frequency = 38.4 MHz/return value
 */
uint16_t dwt_calibratesleepcnt(void)
{
    uint16_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CALIBRATESLEEPCNT, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief sets the sleep counter to new value, this function programs the high 16-bits of the 28-bit counter
 *
 * NOTE: this function needs to be run before dwt_configuresleep, also the SPI frequency has to be < 3MHz
 *
 * input parameters
 * @param sleepcnt - this it value of the sleep counter to program
 *
 * output parameters
 *
 * no return value
 */
void dwt_configuresleepcnt(uint16_t sleepcnt)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGURESLEEPCNT, 0, (void *)&sleepcnt);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief configures the device for both DEEP_SLEEP and SLEEP modes, and on-wake mode
 * i.e. before entering the sleep, the device should be programmed for TX or RX, then upon "waking up" the TX/RX settings
 * will be preserved and the device can immediately perform the desired action TX/RX
 *
 * NOTE: e.g. Tag operation - after deep sleep, the device needs to just load the TX buffer and send the frame
 *
 *      mode:
 *      DWT_PGFCAL       0x0800 - Re-enable receiver on wake-up.
 *      DWT_GOTORX       0x0200
 *      DWT_GOTOIDLE     0x0100
 *      DWT_SEL_OPS      0x0040 | 0x0080
 *      DWT_LOADOPS      0x0020
 *      DWT_LOADLDO      0x0010
 *      DWT_LOADDGC      0x0008
 *      DWT_LOADBIAS     0x0004
 *      DWT_RUNSAR       0x0002
 *      DWT_CONFIG       0x0001 - download the AON array into the HIF (configuration download)
 *
 *      wake: wake up parameters
 *      DWT_SLP_CNT_RPT  0x40 - sleep counter loop after expiration
 *      DWT_PRESRVE_SLP  0x20 - allows for SLEEP_EN bit to be "preserved", although it will self-clear on wake up
 *      DWT_WAKE_WK      0x10 - wake up on WAKEUP PIN
 *      DWT_WAKE_CS      0x8 - wake up on chip select
 *      DWT_BR_DET       0x4 - enable brownout detector during sleep/deep sleep
 *      DWT_SLEEP        0x2 - enable sleep
 *      DWT_SLP_EN       0x1 - enable sleep/deep sleep functionality
 *
 * input parameters
 * @param mode - config on-wake parameters
 * @param wake - config wake up parameters
 *
 * output parameters
 *
 * no return value
 */
void dwt_configuresleep(uint16_t mode, uint8_t wake)
{
    struct dwt_configure_sleep_s tmp = { mode, wake };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGURESLEEP, 0, (void *)&tmp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 *
 * @brief this function clears the AON configuration in DW3000
 *
 * input parameters:
 *
 * output parameters
 *
 * no return value
 */
void dwt_clearaonconfig(void)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CLEARAONCONFIG, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function puts the device into deep sleep or sleep. dwt_configuresleep() should be called first
 * to configure the sleep and on-wake/wake-up parameters
 *
 * input parameters
 * @param idle_rc - if this is set to DWT_DW_IDLE_RC, the auto INIT2IDLE bit will be cleared prior to going to sleep
 *                  thus after wakeup device will stay in IDLE_RC state
 *
 * output parameters
 *
 * no return value
 */
void dwt_entersleep(int idle_rc)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_ENTERSLEEP, idle_rc, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief sets the auto TX to sleep bit. This means that after a frame
 * transmission the device will enter deep sleep mode. The dwt_configuresleep() function
 * needs to be called before this to configure the on-wake settings
 *
 * NOTE: the IRQ line has to be low/inactive (i.e. no pending events)
 *
 * input parameters
 * @param enable - 1 to configure the device to enter deep sleep after TX, 0 - disables the configuration
 *
 * output parameters
 *
 * no return value
 */
void dwt_entersleepaftertx(int enable)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_ENTERSLEEPAFTERTX, enable, NULL);
}

#ifdef WIN32
/*! ------------------------------------------------------------------------------------------------------------------
 * @fn dwt_spicswakeup()
 *
 * @brief wake up the device from sleep mode using the SPI read,
 * the device will wake up on chip select line going low if the line is held low for at least 500us.
 * To define the length depending on the time one wants to hold
 * the chip select line low, use the following formula:
 *
 *      length (bytes) = time (s) * byte_rate (Hz)
 *
 * where fastest byte_rate is spi_rate (Hz) / 8 if the SPI is sending the bytes back-to-back.
 * To save time and power, a system designer could determine byte_rate value more precisely.
 *
 * NOTE: Alternatively the device can be waken up with WAKE_UP pin if configured for that operation
 *
 * input parameters
 * @param buff   - this is a pointer to the dummy buffer which will be used in the SPI read transaction used for the WAKE UP of the device
 * @param length - this is the length of the dummy buffer
 *
 * output parameters
 *
 * returns DWT_SUCCESS for success, or DWT_ERROR for error
 */
int dwt_spicswakeup(uint8_t *buff, uint16_t length)
{
    struct dwt_spi_cs_wakeup_s tmp = { buff, length };
    return dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SPICSWAKEUP, 0, (void *)&tmp);
}
#endif

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function is used to register the different callbacks called when one of the corresponding event occurs.
 *
 * NOTE: Callbacks can be undefined (set to NULL). In this case, dwt_isr() will process the event as usual but the 'null'
 * callback will not be called.
 *
 * input parameters
 * @param cbTxDone - the pointer to the TX confirmation event callback function
 * @param cbRxOk - the pointer to the RX good frame event callback function
 * @param cbRxTo - the pointer to the RX timeout events callback function
 * @param cbRxErr - the pointer to the RX error events callback function
 * @param cbSPIErr - the pointer to the SPI error events callback function
 * @param cbSPIRdy - the pointer to the SPI ready events callback function
 *
 * output parameters
 *
 * no return value
 */
void dwt_setcallbacks(dwt_cb_t cbTxDone, dwt_cb_t cbRxOk, dwt_cb_t cbRxTo, dwt_cb_t cbRxErr, dwt_cb_t cbSPIErr, dwt_cb_t cbSPIRdy)
{
    dw->callbacks.cbTxDone = cbTxDone;
    dw->callbacks.cbRxOk = cbRxOk;
    dw->callbacks.cbRxTo = cbRxTo;
    dw->callbacks.cbRxErr = cbRxErr;
    dw->callbacks.cbSPIErr = cbSPIErr;
    dw->callbacks.cbSPIRdy = cbSPIRdy;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function checks if the IRQ line is active - this is used instead of interrupt handler
 *
 * input parameters
 *
 * output parameters
 *
 * return value is 1 if the IRQS bit is set and 0 otherwise
 */
uint8_t dwt_checkirq(void)
{
    uint8_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CHECKIRQ, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function checks if the DW3000 is in IDLE_RC state
 *
 * input parameters
 *
 * output parameters
 *
 * return value is 1 if the IDLE_RC bit is set and 0 otherwise
 */
uint8_t dwt_checkidlerc(void)
{
    uint8_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CHECKIDLERC, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is the DW3000's general Interrupt Service Routine. It will process/report the following events:
 *          - RXFCG (through cbRxOk callback)
 *          - TXFRS (through cbTxDone callback)
 *          - RXRFTO/RXPTO (through cbRxTo callback)
 *          - RXPHE/RXFCE/RXRFSL/RXSFDTO/AFFREJ/LDEERR (through cbRxErr callback)
 *        For all events, corresponding interrupts are cleared and necessary resets are performed. In addition, in the RXFCG case,
 *        received frame information and frame control are read before calling the callback. If double buffering is activated, it
 *        will also toggle between reception buffers once the reception callback processing has ended.
 *
 *        /!\ This version of the ISR supports double buffering but does not support automatic RX re-enabling!
 *
 * NOTE:  In PC based system using (Cheetah or ARM) USB to SPI converter there can be no interrupts, however we still need something
 *        to take the place of it and operate in a polled way. In an embedded system this function should be configured to be triggered
 *        on any of the interrupts described above.

 * input parameters
 *
 * output parameters
 *
 * no return value
 */
volatile unsigned char dwt_isr_flag = 0;
void dwt_isr(void)
{
		dwt_isr_flag = 1;
//		return;
	
    dw->dwt_driver->dwt_ops->isr(dw);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function enables the specified events to trigger an interrupt.
 * The following events can be found in SYS_ENABLE_LO and SYS_ENABLE_HI registers.
 *
 *
 * input parameters:
 * @param bitmask_lo - sets the events in SYS_ENABLE_LO_ID register which will generate interrupt
 * @param bitmask_hi - sets the events in SYS_ENABLE_HI_ID register which will generate interrupt
 * @param operation  - if set to DWT_ENABLE_INT additional interrupts as selected in the bitmask are enabled
 *                   - if set to DWT_ENABLE_INT_ONLY the interrupts in the bitmask are forced to selected state -
 *                      i.e. the mask is written to the register directly.
 *                   - otherwise (if set to DWT_DISABLE_INT) clear the interrupts as selected in the bitmask
 * output parameters
 *
 * no return value
 */
void dwt_setinterrupt(uint32_t bitmask_lo, uint32_t bitmask_hi, dwt_INT_options_e INT_options)
{
    dw->dwt_driver->dwt_ops->compat.set_interrupt(dw, bitmask_lo, bitmask_hi, INT_options);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to set the PAN ID
 *
 * input parameters
 * @param panID - this is the PAN ID
 *
 * output parameters
 *
 * no return value
 */
void dwt_setpanid(uint16_t panID)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETPANID, 0, (void *)&panID);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to set 16-bit (short) address
 *
 * input parameters
 * @param shortAddress - this sets the 16 bit short address
 *
 * output parameters
 *
 * no return value
 */
void dwt_setaddress16(uint16_t shortAddress)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETADDRESS16, 0, (void *)&shortAddress);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to set the EUI 64-bit (long) address
 *
 * input parameters
 * @param eui64 - this is the pointer to a buffer that contains the 64bit address
 *
 * output parameters
 *
 * no return value
 */
void dwt_seteui(uint8_t *eui64)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETEUI, 0, (void *)eui64);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to get the EUI 64-bit from the DW3000
 *
 * input parameters
 * @param eui64 - this is the pointer to a buffer that will contain the read 64-bit EUI value
 *
 * output parameters
 *
 * no return value
 */
void dwt_geteui(uint8_t *eui64)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_GETEUI, 0, (void *)eui64);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read from AON memory
 *
 * input parameters
 * @param aon_address - this is the address of the memory location to read
 *
 * output parameters - None
 *
 * returns 8-bits read from given AON memory address
 */
uint8_t dwt_aon_read(uint16_t aon_address)
{
    struct dwt_aon_read_s tmp = { 0, aon_address };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_AONREAD, 0, (void *)&tmp);
    return tmp.ret_val;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to write to AON memory
 *
 * @param aon_address - this is the address of the memory location to write
 * @param aon_write_data - this is the data to write
 *
 * output parameters - None
 *
 * no return value
 *
 */
void dwt_aon_write(uint16_t aon_address, uint8_t aon_write_data)
{
    struct dwt_aon_write_s tmp = { aon_address, aon_write_data };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_AONWRITE, 0, (void *)&tmp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the OTP data from given address into provided array
 *
 * input parameters
 * @param address - this is the OTP address to read from
 * @param array - this is the pointer to the array into which to read the data
 * @param length - this is the number of 32 bit words to read (array needs to be at least this length)
 *
 * output parameters
 *
 * no return value
 */
void dwt_otpread(uint16_t address, uint32_t *array, uint8_t length)
{
    struct dwt_otp_read_s rd = { address, array, length };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_OTPREAD, 0, &rd);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to enable the frame filtering - (the default option is to
 * accept any data and ACK frames with correct destination address
 *
 * input parameters
 * @param enabletype (bitmask) - enables/disables the frame filtering and configures 802.15.4 type
 *       DWT_FF_ENABLE_802_15_4      0x2             // use 802.15.4 filtering rules
 *       DWT_FF_DISABLE              0x0             // disable FF
 * @param filtermode (bitmask) - configures the frame filtering options according to
 *       DWT_FF_BEACON_EN            0x001           // beacon frames allowed
 *       DWT_FF_DATA_EN              0x002           // data frames allowed
 *       DWT_FF_ACK_EN               0x004           // ack frames allowed
 *       DWT_FF_MAC_EN               0x008           // mac control frames allowed
 *       DWT_FF_RSVD_EN              0x010           // reserved frame types allowed
 *       DWT_FF_MULTI_EN             0x020           // multipurpose frames allowed
 *       DWT_FF_FRAG_EN              0x040           // fragmented frame types allowed
 *       DWT_FF_EXTEND_EN            0x080           // extended frame types allowed
 *       DWT_FF_COORD_EN             0x100           // behave as coordinator (can receive frames with no dest address (PAN ID has to match))
 *       DWT_FF_IMPBRCAST_EN         0x200           // allow MAC implicit broadcast
 *
 * output parameters
 *
 * no return value
 */
void dwt_configureframefilter(uint16_t enabletype, uint16_t filtermode)
{
    struct dwt_configure_ff_s tmp = { enabletype, filtermode };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGUREFRAMEFILTER, 0, (void *)&tmp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function is used to calculate 8-bit CRC, it uses 100000111 polynomial (i.e. P(x) = x^8+ x^2+ x^1+ x^0)
 *
 * input parameters:
 * @param byteArray     - data to calculate CRC for
 * @param flen          - length of byteArray
 * @param crcInit       - initialisation value for CRC calculation
 *
 * output parameters
 *
 * returns 8-bit calculate CRC value
 */
uint8_t dwt_generatecrc8(const uint8_t *byteArray, int len, uint8_t crcRemainderInit)
{
#ifdef DWT_ENABLE_CRC
    uint8_t data;
    int byte;

    /*
     * Divide the message by the polynomial, a byte at a time.
     */
    for (byte = 0; byte < len; ++byte)
    {
        data = byteArray[byte] ^ crcRemainderInit;
        crcRemainderInit = crcTable[data]; // ^ (crcRemainderInit << 8);
    }
#endif //DWT_ENABLE_CRC
    /*
     * The final remainder is the CRC.
     */
    return (crcRemainderInit);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to enable SPI CRC check in DW3000
 *
 * input parameters
 * @param crc_mode - if set to DWT_SPI_CRC_MODE_WR then SPI CRC checking will be performed in DW3000 on each SPI write
 *                   last byte of the SPI write transaction needs to be the 8-bit CRC, if it does not match
 *                   the one calculated by DW3000 SPI CRC ERROR event will be set in the status register (SYS_STATUS_SPICRC)
 *
 * @param spireaderr_cb - this needs to contain the callback function pointer which will be called when SPI read error
 *                        is detected (when the DW3000 generated CRC does not match the one calculated by  dwt_generatecrc8
 *                        following the SPI read transaction)
 *
 * output parameters
 *
 * no return value
 */
void dwt_enablespicrccheck(dwt_spi_crc_mode_e crc_mode, dwt_spierrcb_t spireaderr_cb)
{
    struct dwt_enable_spi_crc_check_s tmp = { crc_mode, spireaderr_cb };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_ENABLESPICRCCHECK, 0, (void *)&tmp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This call enables the auto-ACK feature. If the responseDelayTime (parameter) is 0, the ACK will be sent a.s.a.p.
 * otherwise it will be sent with a programmed delay (in symbols), max is 255.
 * NOTE: needs to have frame filtering enabled as well
 *
 * input parameters
 * @param responseDelayTime - if non-zero the ACK is sent after this delay, max is 255.
 * @param enable - enables or disables the auto-ACK feature
 *
 * output parameters
 *
 * no return value
 */
void dwt_enableautoack(uint8_t responseDelayTime, int enable)
{
    struct dwt_enable_auto_ack_s tmp = { responseDelayTime, enable };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_ENABLEAUTOACK, 0, (void *)&tmp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This sets the receiver turn on delay time after a transmission of a frame
 *
 * input parameters
 * @param rxDelayTime - (20 bits) - the delay is in UWB microseconds
 *
 * output parameters
 *
 * no return value
 */
void dwt_setrxaftertxdelay(uint32_t rxDelayTime)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETRXAFTERTXDELAY, 0, (void *)&rxDelayTime);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function resets the DW3000
 *
 * NOTE: SPI rate must be <= 7MHz before a call to this function as the device will use FOSC/4 as part of internal reset
 *
 * input parameters:
 *
 * output parameters
 *
 * no return value
 */
void dwt_softreset(void)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SOFTRESET, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the data from the RX buffer, from an offset location give by offset parameter
 *
 * input parameters
 * @param buffer - the buffer into which the data will be read
 * @param length - the length of data to read (in bytes)
 * @param rxBufferOffset - the offset in the rx buffer from which to read the data
 *
 * output parameters
 *
 * no return value
 */
void dwt_readrxdata(uint8_t *buffer, uint16_t length, uint16_t rxBufferOffset)
{
    dw->dwt_driver->dwt_ops->compat.read_rx_data(dw, buffer, length, rxBufferOffset);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the data from the RX scratch buffer, from an offset location given by offset parameter.
 *
 * input parameters
 * @param buffer - the buffer into which the data will be read
 * @param length - the length of data to read (in bytes)
 * @param rxBufferOffset - the offset in the rx buffer from which to read the data
 *
 * The Scratch buffer is an special 127-bytes buffer which can be used as an intermediate holder during AES operations.
 *
 * output parameters
 *
 * no return value
 */
void dwt_read_rx_scratch_data(uint8_t *buffer, uint16_t length, uint16_t rxBufferOffset)
{
    //!!Check later if needs range protection.
    struct dwt_rw_data_s rd = { buffer, length, rxBufferOffset };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READRXSCRATCHDATA, 0, &rd);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the 18 bit data from the Accumulator buffer, from an offset location give by offset parameter
 *        for 18 bit complex samples, each sample is 6 bytes (3 real and 3 imaginary)
 *
 *
 * NOTE: Because of an internal memory access delay when reading the accumulator the first octet output is a dummy octet
 *       that should be discarded. This is true no matter what sub-index the read begins at.
 *
 * input parameters
 * @param buffer - the buffer into which the data will be read
 * @param length - the length of data to read (in bytes)
 * @param accOffset - the offset in the acc buffer from which to read the data, this is a complex sample index
 *                    e.g. to read 10 samples starting at sample 100
 *                    buffer would need to be >= 10*6 + 1, length is 61 (1 is for dummy), accOffset is 100
 *
 * output parameters
 *
 * no return value
 */
void dwt_readaccdata(uint8_t *buffer, uint16_t len, uint16_t accOffset)
{
    dw->dwt_driver->dwt_ops->compat.read_acc_data(dw, buffer, len, accOffset);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the crystal offset (relating to the frequency offset of the far DW3000 device compared to this one)
 *        Note: the returned signed 16-bit number should be divided by 16 to get ppm offset.
 *
 * input parameters - NONE
 *
 * return value - the (int12) signed offset value. (s[6:-4])
 *                A positive value means the local RX clock is running faster than the remote TX device.
 */
int16_t dwt_readclockoffset(void)
{
    int16_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READCLOCKOFFSET, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the RX carrier integrator value (relating to the frequency offset of the TX node)
 *
 * input parameters - NONE
 *
 * return value - the (int32_t) signed carrier integrator value.
 *                A positive value means the local RX clock is running faster than the remote TX device.
 */
int32_t dwt_readcarrierintegrator(void)
{
    int32_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READCARRIERINTEGRATOR, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function enables CIA diagnostic data. When turned on the following registers will be logged:
 * IP_TOA_LO, IP_TOA_HI, STS_TOA_LO, STS_TOA_HI, STS1_TOA_LO, STS1_TOA_HI, CIA_TDOA_0, CIA_TDOA_1_PDOA, CIA_DIAG_0, CIA_DIAG_1
 *
 * input parameters
 * @param enable_mask :     DW_CIA_DIAG_LOG_MAX (0x8)   //CIA to copy to swinging set a maximum set of diagnostic registers in Double Buffer mode
 *                          DW_CIA_DIAG_LOG_MID (0x4)   //CIA to copy to swinging set a medium set of diagnostic registers in Double Buffer mode
 *                          DW_CIA_DIAG_LOG_MIN (0x2)   //CIA to copy to swinging set a minimal set of diagnostic registers in Double Buffer mode
 *                          DW_CIA_DIAG_LOG_ALL (0x1)   //CIA to log all diagnostic registers
 *                          DW_CIA_DIAG_LOG_OFF (0x0)   //CIA to log reduced set of diagnostic registers
 *
 * output parameters
 *
 * no return value
 */
void dwt_configciadiag(uint8_t enable_mask)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGCIADIAG, 0, (void *)&enable_mask);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function reads the STS signal quality index
 *
 * input parameters
 * @param rxStsQualityIndex - the (int16_t) signed STS quality index value.
 *
 * output parameters
 * return value - >=0 for good and < 0 if bad STS quality.
 *
 * Note: For the 64 MHz PRF if value is >= 90% of the STS length then we can assume good STS reception.
 *       Otherwise the STS timestamp may not be accurate.
 */
int dwt_readstsquality(int16_t *rxStsQualityIndex)
{
    return dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READSTSQUALITY, 0, (void *)rxStsQualityIndex);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function reads the STS status
 *
 * input parameters
 * @param stsstatus - the (uint8_t) STS status value.
 * @param sts_num   - 0 for 1st STS, 1 for 2nd STS (2nd only valid when PDOA Mode 3 is used)
 *
 * output parameters
 * return value 0 for good/valid STS < 0 if bad STS quality.
 */
int dwt_readstsstatus(uint16_t *stsStatus, int sts_num)
{
    return dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READSTSSTATUS, sts_num, (void *)stsStatus);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function reads the RX signal quality diagnostic data
 *
 * input parameters
 * @param diagnostics - diagnostic structure pointer, this will contain the diagnostic data read from the DW3000
 *
 * output parameters
 *
 * no return value
 */
void dwt_readdiagnostics(dwt_rxdiag_t *diagnostics)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READDIAGNOSTICS, 0, (void *)diagnostics);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to enable/disable the event counter in the IC
 *
 * input parameters
 * @param - enable - 1 enables (and reset), 0 disables the event counters
 * output parameters
 *
 * no return value
 */
void dwt_configeventcounters(int enable)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGEVENTCOUNTERS, enable, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the event counters in the IC
 *
 * input parameters
 * @param counters - pointer to the dwt_deviceentcnts_t structure which will hold the read data
 *
 * output parameters
 *
 * no return value
 */
void dwt_readeventcounters(dwt_deviceentcnts_t *counters)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READEVENTCOUNTERS, 0, (void *)counters);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to program 32-bit value into the DW3000 OTP memory.
 *
 * input parameters
 * @param value - this is the 32-bit value to be programmed into OTP
 * @param address - this is the 16-bit OTP address into which the 32-bit value is programmed
 *
 * output parameters
 *
 * returns DWT_SUCCESS for success, or DWT_ERROR for error
 */
int dwt_otpwriteandverify(uint32_t value, uint16_t address)
{
    struct dwt_opt_write_and_verify_s tmp = { value, address };
    return dw->dwt_driver->dwt_ops->ioctl(dw, DWT_OTPWRITEANDVERIFY, 0, (void *)&tmp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to set up Tx/Rx GPIOs which could be used to control LEDs
 * Note: not completely IC dependent, also needs board with LEDS fitted on right I/O lines
 *       this function enables GPIOs 2 and 3 which are connected to LED3 and LED4 on EVB1000
 *
 * input parameters
 * @param mode - this is a bit field interpreted as follows:
 *          - bit 0: 1 to enable LEDs, 0 to disable them
 *          - bit 1: 1 to make LEDs blink once on init. Only valid if bit 0 is set (enable LEDs)
 *          - bit 2 to 7: reserved
 *
 * output parameters none
 *
 * no return value
 */
void dwt_setleds(uint8_t mode)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETLEDS, 0, (void *)&mode);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to adjust the crystal frequency
 *
 * input parameters:
 * @param   value - crystal trim value (in range 0x0 to 0x3F) 64 steps (~1.65ppm per step)
 *
 * output parameters
 *
 * no return value
 */
void dwt_setxtaltrim(uint8_t value)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETXTALTRIM, 0, (void *)&value);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function returns the value of XTAL trim that has been applied during initialisation (dwt_init). This can
 *        be either the value read in OTP memory or a default value.
 *
 * NOTE: The value returned by this function is the initial value only! It is not updated on dwt_setxtaltrim calls.
 *
 * input parameters
 *
 * output parameters
 *
 * returns the XTAL trim value set upon initialisation
 */
uint8_t dwt_getxtaltrim(void)
{
    uint8_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_GETXTALTRIM, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function disables repeated frames from being generated.
 *
 * input parameters:
 * None
 *
 * output parameters:
 * None
 *
 * No return value
 */
void dwt_stop_repeated_frames(void)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_STOPREPEATEDFRAMES, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function enables repeated frames to be generated given a frame repetition rate.
 *
 * input parameters:
 * @param framerepetitionrate - Value specifying the rate at which frames will be repeated.
 *                            If the value is less than the frame duration, the frames are sent
 *                            back-to-back.
 *
 * output parameters:
 * None
 *
 * No return value
 */
void dwt_repeated_frames(uint32_t framerepetitionrate)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_REPEATEDFRAMES, 0, (void *)&framerepetitionrate);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function will enable a repeated continuous waveform on the device
 *
 * input parameters:
 * @param cw_enable: CW mode enable
 * @param cw_mode_config: CW configuration mode.
 *
 * output parameters:
 *
 */
void dwt_repeated_cw(int cw_enable, int cw_mode_config)
{
    struct dwt_repeated_cw_s tmp = { cw_enable, cw_mode_config };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_REPEATEDCW, 0, (void *)&tmp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function sets the DW3000 to transmit cw signal at specific channel frequency
 *
 * input parameters
 *
 * output parameters
 *
 * no return value
 */
void dwt_configcwmode(void)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGCWMODE, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function sets the DW3000 to continuous tx frame mode for regulatory approvals testing.
 *
 * input parameters:
 * @param framerepetitionrate - This is a 32-bit value that is used to set the interval between transmissions.
 *  The minimum value is 2. The units are approximately 4 ns. (or more precisely 512/(499.2e6*256) seconds)).
 *
 * output parameters
 *
 * no return value
 */
void dwt_configcontinuousframemode(uint32_t framerepetitionrate)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGCONTINUOUSFRAMEMODE, 0, (void *)&framerepetitionrate);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function stops the continuous tx frame mode.
 *
 * input parameters:
 *
 * output parameters
 *
 * no return value
 */
void dwt_disablecontinuousframemode(void)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_DISABLECONTINUOUSFRAMEMODE, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function reads the raw battery voltage and temperature values of the DW IC.
 * The values read here will be the current values sampled by DW IC AtoD converters.
 *
 *
 * input parameters:
 *
 * output parameters
 *
 * returns  (temp_raw<<8)|(vbat_raw)
 */
uint16_t dwt_readtempvbat(void)
{
    uint16_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READTEMPVBAT, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function takes in a raw temperature value and applies the conversion factor
 * to give true temperature. The dwt_initialise needs to be called before call to this to
 * ensure pdw3000local->tempP contains the SAR_LTEMP value from OTP.
 *
 * input parameters:
 * @param raw_temp - this is the 8-bit raw temperature value as read by dwt_readtempvbat
 *
 * output parameters:
 *
 * returns: temperature sensor value
 */
float dwt_convertrawtemperature(uint8_t raw_temp)
{
    struct dwt_convert_raw_temp_s tmp = { 0, raw_temp };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONVERTRAWTEMP, 0, (void *)&tmp);
    return tmp.result;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function takes in a raw voltage value and applies the conversion factor
 * to give true voltage. The dwt_initialise needs to be called before call to this to
 * ensure pdw3000local->vBatP contains the SAR_LVBAT value from OTP
 *
 * input parameters:
 * @param raw_voltage - this is the 8-bit raw voltage value as read by dwt_readtempvbat
 *
 * output parameters:
 *
 * returns: voltage sensor value
 */
float dwt_convertrawvoltage(uint8_t raw_voltage)
{
    struct dwt_convert_raw_volt_s tmp = { 0, raw_voltage };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONVERTRAWVBAT, 0, (void *)&tmp);
    return tmp.result;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function reads the temperature of the DW3000 that was sampled
 * on waking from Sleep/Deepsleep. They are not current values, but read on last
 * wakeup if DWT_TANDV bit is set in mode parameter of dwt_configuresleep
 *
 * input parameters:
 *
 * output parameters:
 *
 * returns: 8-bit raw temperature sensor value
 */
uint8_t dwt_readwakeuptemp(void)
{
    uint8_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READWAKEUPTEMP, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function reads the battery voltage of the DW3000 that was sampled
 * on waking from Sleep/Deepsleep. They are not current values, but read on last
 * wakeup if DWT_TANDV bit is set in mode parameter of dwt_configuresleep
 *
 * input parameters:
 *
 * output parameters:
 *
 * returns: 8-bit raw battery voltage sensor value
 */
uint8_t dwt_readwakeupvbat(void)
{
    uint8_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READWAKEUPVBAT, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function determines the adjusted bandwidth setting (PG_DELAY bitfield setting)
 * of the DW3000. The adjustemnt is a result of DW3000 internal PG cal routine, given a target count value it will try to
 * find the PG delay which gives the closest count value.
 * Manual sequencing of TX blocks and TX clocks need to be enabled for either channel 5 or 9.
 * This function presumes that the PLL is already in the IDLE state. Please configure the PLL to IDLE
 * state before calling this function, by calling dwt_configure.
 *
 * input parameters:
 * @param target_count - uint16_t - the PG count target to reach in order to correct the bandwidth
 *
 * output parameters:
 * returns: (uint8_t) The setting that was written to the PG_DELAY register (when calibration completed)
 */
uint8_t dwt_calcbandwidthadj(uint16_t target_count)
{
    struct dwt_calc_bandwidth_adj_s tmp = { 0, target_count };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CALCBANDWIDTHADJ, 0, (void *)&tmp);
    return tmp.result;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function calculates the value in the pulse generator counter register (PGC_STATUS) for a given PG_DELAY
 * This is used to take a reference measurement, and the value recorded as the reference is used to adjust the
 * bandwidth of the device when the temperature changes. This function presumes that the PLL is already in the IDLE
 * state.
 *
 * input parameters:
 * @param pgdly - uint8_t - the PG_DELAY (max value 63) to set (to control bandwidth), and to find the corresponding count value for
 *
 * output parameters:
 * returns (uint16_t) - The count value calculated from the provided PG_DELAY value (from PGC_STATUS) - used as reference
 * for later bandwidth adjustments
 */
uint16_t dwt_calcpgcount(uint8_t pgdly)
{
    struct dwt_calc_pg_count_s tmp = { 0, pgdly };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CALCPGCOUNT, 0, (void *)&tmp);
    return tmp.result;
}

/********************************************************************************************************************/
/*                                                AES BLOCK                                                         */
/********************************************************************************************************************/

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief   This function provides the API for the configuration of the AES key before first usage.
 *
 * input parameters
 * @param   key - pointer to the key which will be programmed to the Key register
 *          Note, key register supports only 128-bit keys.
 *
 * output parameters
 *
 * no return value
 */
void dwt_set_keyreg_128(const dwt_aes_key_t *key)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETKEYREG128, 0, (void *)key);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief   This function provides the API for the configuration of the AES block before its first usage.
 *
 * input parameters
 * @param   pCfg - pointer to the configuration structure, which contains the AES configuration data.
 *
 * output parameters
 *
 * no return value
 */
void dwt_configure_aes(const dwt_aes_config_t *pCfg)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGUREAES, 0, (void *)pCfg);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief   This gets mic size in bytes and convert it to value to write in AES_CFG
 * @param   mic_size_in_bytes - mic size in bytes.
 *
 * @Return  dwt_mic_size_e - reg value number
 */
dwt_mic_size_e dwt_mic_size_from_bytes(uint8_t mic_size_in_bytes)
{
    struct dwt_mic_size_from_bytes_s tmp = { MIC_0, mic_size_in_bytes };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_MICSIZEFROMBYTES, 0, (void *)&tmp);
    return tmp.result;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief   This function provides the API for the job of encrypt/decrypt the data block
 *
 *          128 bit key shall be pre-loaded with dwt_set_aes_key()
 *          dwt_configure_aes
 *
 *          supports AES_KEY_Src_Register mode only
 *          packet sizes < 127
 *          note, the "nonce" shall be unique for every transaction
 *
 * input parameters
 * @param job - pointer to AES job, contains data info and encryption info.
 * @param core_type - Core type
 *
 * @return  AES_STS_ID status bits
 */
int8_t dwt_do_aes(dwt_aes_job_t *job, dwt_aes_core_type_e core_type)
{
    struct dwt_do_aes_s tmp = { 0, job, core_type };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_DOAES, 0, (void *)&tmp);
    return tmp.result;
}

/****************************************************************************************************************************************************
 *
 * Declaration of platform-dependent lower level functions.
 *
 ****************************************************************************************************************************************************/

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  This function wakeup device by an IO pin
 *
 * @param None
 *
 * output parameters
 *
 * no return value
 */
void dwt_wakeup_ic(void)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_WAKEUP, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this reads the device ID and checks if it is the right one
 *
 * input parameters
 * None
 *
 * output parameters
 *
 * returns DWT_SUCCESS for success, or DWT_ERROR for error
 */
int dwt_check_dev_id(void)
{
    return dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CHECKDEVID, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 *
 * @brief This function runs the PGF calibration. This is needed prior to reception.
 * Note: If the RX calibration routine fails the device receiver performance will be severely affected, the application should reset and try again
 *
 * input parameters
 * @param ldoen    -   if set to 1 the function will enable LDOs prior to calibration and disable afterwards.
 *
 * return result of PGF calibration (DWT_ERROR/-1 = error)
 */
int dwt_run_pgfcal(void)
{
    return dw->dwt_driver->dwt_ops->ioctl(dw, DWT_RUNPGFCAL, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function runs the PGF calibration. This is needed prior to reception.
 *
 * input parameters
 * @param ldoen    -   if set to 1 the function will enable LDOs prior to calibration and disable afterwards.
 *
 * return result of PGF calibration (0 = error)
 */
int dwt_pgf_cal(int ldoen)
{
    return dw->dwt_driver->dwt_ops->ioctl(dw, DWT_PGF_CAL, ldoen, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief
 * This function will re-calibrate and re-lock the PLL. If the cal/lock is successful DWT_SUCCESS
 * will be returned otherwise DWT_ERROR will be returned
 *
 * input parameters:None
 *
 * output parameters:
 * returns DWT_SUCCESS for success or DWT_ERROR for error.
 */
int dwt_pll_cal(void)
{
    return dw->dwt_driver->dwt_ops->ioctl(dw, DWT_PLL_CAL, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function is used to control what rf port to use for TX/RX.
 *
 * input params :
 * @param rfPort - enum value for selecting desired port
 * @param enable - enum value for enabling or disabling manual control of antenna selction
 *
 * No return value
 */
void dwt_configure_rf_port(dwt_rf_port_selection_e rfPort, dwt_rf_port_ctrl_e enable)
{
    struct dwt_config_rf_port_s tmp = {rfPort, enable};
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGURE_RF_PORT, 0, (void *)&tmp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 *
 * @brief   This function is used to write a 16 bit address to a desired Low-Energy device (LE) address. For frame pending to function when
 * the correct bits are set in the frame filtering configuration via the dwt_configureframefilter. See dwt_configureframefilter for more details.
 *
 * @param addr - the address value to be written to the selected LE register
 * @param leIndex - Low-Energy device (LE) address to write to
 *
 * no return value
 */
void dwt_configure_le_address(uint16_t addr, int leIndex)
{
    struct dwt_configure_le_address_s tmp = { addr, leIndex };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGURELEADDRESS, addr, (void *)&tmp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function configures SFD type only: e.g. IEEE 4a - 8, DW-8, DW-16, or IEEE 4z -8 (binary)
 * The dwt_configure should be called prior to this to configure other parameters
 *
 * input parameters
 * @param sfdType    -   e.g. DWT_SFD_IEEE_4A, DWT_SFD_DW_8, DWT_SFD_DW_16, DWT_SFD_IEEE_4Z
 *
 * return none
 */
void dwt_configuresfdtype(uint8_t sfdType)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_CONFIGURESFDTYPE, 0, (void *)&sfdType);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function allows read from the DW3xxx device 32-bit register
 *
 * input parameters:
 * @param address - ID of the DW3xxx register
 *
 * return - value of the 32-bit register
 *
 */
uint32_t dwt_read_reg(uint32_t address)
{
		uint32_t data;
		dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READ_REG, address, ( void* )&data);
    return data;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function allows write to the DW3xxx device 32-bit register
 *
 * input parameters:
 * @param address - ID of the DW3xxx register
 *        data    - value to write
 *
 */
void dwt_write_reg(uint32_t address, uint32_t data)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_WRITE_REG, address, (void *)data);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function is for backward compatibility with existed code.
 *         Can be used for to write to the DW3000 device registers
 *
 * input parameters:
 * @param recordNumber  - ID of register file or buffer being accessed
 * @param index         - byte index into register file or buffer being accessed
 * @param length        - number of bytes being written
 * @param buffer        - pointer to buffer containing the 'length' bytes to be written
 *
 * output parameters
 *
 * no return value
 */
void dwt_writetodevice(uint32_t regFileID, uint16_t index, uint16_t length, uint8_t *buffer)
{
    dw->dwt_driver->dwt_ops->compat.xfer(dw, regFileID, index, length, buffer, DW3000_SPI_WR_BIT);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function is for backward compatibility with existed code.
 *         Can be used to read from the DW3000 device registers
 *
 * @param recordNumber  - ID of register file or buffer being accessed
 * @param index         - byte index into register file or buffer being accessed
 * @param length        - number of bytes being read
 * @param buffer        - pointer to buffer in which to return the read data.
 *
 * output parameters
 *
 * no return value
 */
void dwt_readfromdevice(uint32_t regFileID, uint16_t index, uint16_t length, uint8_t *buffer)
{
    dw->dwt_driver->dwt_ops->compat.xfer(dw, regFileID, index, length, buffer, DW3000_SPI_RD_BIT);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function writes a value to the system status register (lower).
 *
 * input parameters
 * @param mask - mask value to send to the system status register (lower 32-bits).
 *               e.g. "SYS_STATUS_TXFRS_BIT_MASK" to clear the TX frame sent event.
 *
 * return none
 */
void dwt_writesysstatuslo(uint32_t mask)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_WRITESYSSTATUSLO, 0, (void *)&mask);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function writes a value to the system status register (higher).
 *
 * input parameters
 * @param mask - mask value to send to the system status register (higher bits).
 *               NOTE: Be aware that the size of this register varies per device.
 *               DW3000 devices only require a 16-bit mask value typecast to 32-bit.
 *               DW3700 devices only require a 16-bit mask value typecast to 32-bit.
 *               DW3750 devices require a 32-bit mask value.
 *
 * return none
 */
void dwt_writesysstatushi(uint32_t mask)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_WRITESYSSTATUSHI, 0, (void *)&mask);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function reads the current value of the system status register (lower 32 bits)
 *
 * input parameters
 *
 * return A uint32_t value containing the value of the system status register (lower 32 bits)
 */
uint32_t dwt_readsysstatuslo(void)
{
    uint32_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READSYSSTATUSLO, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function reads the current value of the system status register (higher bits)
 *
 * input parameters
 *
 * return A uint32_t value containing the value of the system status register (higher bits)
 *        NOTE: Be aware that the size of this register varies per device.
 *        DW3000 devices will return a 16-bit value of the register that is typecast to a 32-bit value.
 *        DW3700 devices will return a 16-bit value of the register that is typecast to a 32-bit value.
 *        DW3750 devices will return a 'true' 32-bit value of the register.
 */
uint32_t dwt_readsysstatushi(void)
{
    uint32_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READSYSSTATUSHI, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function writes a value to the Receiver Double Buffer status register.
 *
 * input parameters
 * @param mask - mask value to send to the register.
 *               e.g. "RDB_STATUS_CLEAR_BUFF0_EVENTS" to clear the clear buffer 0 events.
 *
 * return none
 */
void dwt_writerdbstatus(uint8_t mask)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_WRITERDBSTATUS, 0, (void *)&mask);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function reads the current value of the Receiver Double Buffer status register.
 *
 * input parameters
 *
 * return A uint8_t value containing the value of the Receiver Double Buffer status register.
 */
uint8_t dwt_readrdbstatus(void)
{
    uint8_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READRDBSTATUS, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function will read the frame length of the last received frame.
 *        This function presumes that a good frame or packet has been received.
 *
 * input parameters
 *
 * return frame_len - A uint16_t with the number of octets in the received frame.
 */
uint16_t dwt_getframelength(void)
{
    uint16_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_GETFRAMELENGTH, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the value stored in CIA_ADJUST_ID register
 *
 * input parameters
 *
 * output parameters
 *
 * returns value stored in CIA_ADJUST_ID register
 */
uint32_t dwt_readpdoaoffset(void)
{
    uint32_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_READPDOAOFFSET, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function will set the value to the CIA_ADJUST_ID register.
 *
 * input parameters
 * @param offset - the offset value to be written into the CIA_ADJUST_ID register.
 *
 * return None.
 */
void dwt_setpdoaoffset(uint16_t offset)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETPDOAOFFSET, 0, (void *)&offset);
}
/* BEGIN: CHIP_SPECIFIC_SECTION D0 */

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function enables the specified double RX buffer to trigger an interrupt.
 * The following events can be found in RDB_STAT_EN_ID registers.
 *
 * input parameters:
 * @param bitmask    - sets the events in RDB_STAT_EN_ID register which will generate interrupt
 * @param operation  - if set to DWT_ENABLE_INT additional interrupts as selected in the bitmask are enabled
 *                   - if set to DWT_ENABLE_INT_ONLY the interrupts in the bitmask are forced to selected state -
 *                      i.e. the mask is written to the register directly.
 *                   - otherwise (if set to DWT_DISABLE_INT) clear the interrupts as selected in the bitmask
 * output parameters
 *
 * no return value
 */
void dwt_setinterrupt_db(uint8_t bitmask, dwt_INT_options_e INT_options)
{
    struct dwt_set_interrupt_db_s tmp = { bitmask, INT_options };
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SETINTERUPTDB, 0, (void *)&tmp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This resets the DW3700 device including the semaphore.
 *
 * input parameters None
 *
 * output parameters None
 *
 * return None
 */
void dwt_softreset_fcmd(void)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SOFTRESETFCMD, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This resets the DW3700 device without the semaphore.
 *
 * input parameters None
 *
 * output parameters None
 *
 * return None
 */
void dwt_softreset_no_sema_fcmd(void)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_SOFTRESETNOSEMAFCMD, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 *
 * @brief Request access to the device registers, using the dual SPI semaphore request command. If the semaphore is available,
 * the semaphore will be given, this will be shown by the returned status value.
 *
 * input parameters
 * @param
 *
 * @return semaphore value
 */
uint8_t dwt_ds_sema_request(void)
{
    uint8_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_DSSEMAREQUEST, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 *
 * @brief Release the semaphore that was taken by this host
 *
 * input parameters
 *
 * output parameters
 *
 * return None
 */
void dwt_ds_sema_release(void)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_DSSEMARELEASE, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This can be used by host on the SPI2 to force taking of the semaphore. Take semaphore even if it is not available.
 *        This does not apply to host on SPI1, only host on SPI2 can force taking of the semaphore.
 *
 * input parameters
 *
 * output parameters
 *
 * return None
 */
void dwt_ds_sema_force(void)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_DSSEMAFORCE, 0, NULL);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief Reports the semaphore status.
 *
 * input parameters
 *
 * output parameters
 *
 * @return semaphore value
 */
uint8_t dwt_ds_sema_status(void)
{
    uint8_t tmp = 0;
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_DSSEMASTATUS, 0, (void *)&tmp);
    return tmp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief With this API each host can prevent the device going into Sleep/Deepsleep state.
 * By default it is possible for either host to place the device into Sleep/Deepsleep. This may not be desirable,
 * thus a host once it is granted access can set a SLEEP_DISABLE bit in the register
 * to prevent the other host from putting the device to sleep once it gives up its access.
 *
 * @param host_sleep_en - HOST_EN_SLEEP: clears the bit - allowing the the device to go to sleep.
 *                        HOST_DIS_SLEEP: sets the bit to prevent the device from going to sleep
 *
 * return None
 */
void dwt_ds_en_sleep(dwt_host_sleep_en_e host_sleep_en)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_DSENSLEEP, 0, (void *)&host_sleep_en);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function enables or disables the equaliser block within in the CIA. The equaliser should be used when
 * receiving from devices which transmit using a Symmetric Root Raised Cosine pulse shape. The equaliser will adjust
 * the CIR to give improved receive timestamp results. Normally, this is left disabled (the default value), which
 * gives the best receive timestamp performance when interworking with devices (like this IC) that use the
 * IEEE 802.15.4z recommended minimum precursor pulse shape.
 *
 * @param en - DWT_EQ_ENABLED or DWT_EQ_DISABLED, enables/disables the equaliser block
 */
void dwt_enable_disable_eq(uint8_t en)
{
    dw->dwt_driver->dwt_ops->ioctl(dw, DWT_ENABLEDISABLEEQ, 0, (void *)&en);
}

/* END: CHIP_SPECIFIC_SECTION D0 */
