/*! ------------------------------------------------------------------------------------------------------------------
 * @file    deca_device.c
 * @brief   Decawave device configuration and control functions
 *
 * @attention
 *
 * Copyright 2013 - 2021 (c) Decawave Ltd, Dublin, Ireland.
 *
 * All rights reserved.
 *
 */

#include "deca_device_api.h"
#include "deca_interface.h"
#include "deca_types.h"
#include "deca_regs.h"
//#include "deca_version.h"
//#include <assert.h>
#include <stdint.h>
#include <stdlib.h>

//#define DWT_API_ERROR_CHECK  /* API checks config input parameters */

// -------------------------------------------------------------------------------------------------------------------
// Device Data for DW3000 Transceiver control
//
struct dwt_local_data_s
{
    uint32_t partID; // IC Part ID - read during initialisation
    uint32_t lotID; // IC Lot ID - read during initialisation
    uint8_t bias_tune; // bias tune code
    uint8_t dgc_otp_set; // Flag to check if DGC values are programmed in OTP
    uint8_t vBatP; // IC V bat read during production and stored in OTP (Vmeas @ 3.0V)
    uint8_t tempP; // IC temp read during production and stored in OTP (Tmeas @ 22C)
    uint8_t longFrames; // Flag in non-standard long frame mode
    uint8_t otprev; // OTP revision number (read during initialisation)
    uint8_t init_xtrim; // initial XTAL trim value read from OTP (or defaulted to mid-range if OTP not programmed)
    uint8_t dblbuffon; // Double RX buffer mode and DB status flag
    uint8_t channel; // Current channel the PLL is configured for
    uint16_t sleep_mode; // Used for automatic reloading of LDO tune and microcode at wake-up
    int16_t ststhreshold; // Threshold for deciding if received STS is good or bad
    dwt_spi_crc_mode_e spicrc; // Use SPI CRC when this flag is true
    uint8_t stsconfig; // STS configuration mode
    uint8_t cia_diagnostic; // CIA dignostic logging level
    dwt_cb_data_t cbData; // Callback data structure
};

typedef struct dwt_local_data_s dwt_local_data_t;

// -------------------------------------------------------------------------------------------------------------------
// Module Macro definitions and enumerations

#define LOCAL_DATA(dw) ((dwt_local_data_t *)(dw->priv))

/* MACRO wrappers for SPI read/write : should be used only internally to DecaDriver */
#define dwt_write32bitreg(dw, addr, value) dwt_write32bitoffsetreg(dw, addr, 0, value)
#define dwt_read32bitreg(dw, addr)         dwt_read32bitoffsetreg(dw, addr, 0)
#define dwt_writefastCMD(dw, cmd)          dwt_writetodevice(dw, cmd, 0, 0, 0)

#define dwt_or8bitoffsetreg(dw, addr, offset, or_val)              dwt_modify8bitoffsetreg(dw, addr, offset, (uint8_t)-1, or_val)
#define dwt_and8bitoffsetreg(dw, addr, offset, and_val)            dwt_modify8bitoffsetreg(dw, addr, offset, and_val, 0)
#define dwt_and_or8bitoffsetreg(dw, addr, offset, and_val, or_val) dwt_modify8bitoffsetreg(dw, addr, offset, and_val, or_val)
#define dwt_set_bit_num_8bit_reg(dw, addr, bit_num)                dwt_modify8bitoffsetreg(dw, addr, 0, (uint8_t)-1, DWT_BIT_MASK(bit_num))
#define dwt_clr_bit_num_8bit_reg(dw, addr, bit_num)                dwt_modify8bitoffsetreg(dw, addr, 0, ~DWT_BIT_MASK(bit_num), 0)

#define dwt_or16bitoffsetreg(dw, addr, offset, or_val)              dwt_modify16bitoffsetreg(dw, addr, offset, (uint16_t)-1, or_val)
#define dwt_and16bitoffsetreg(dw, addr, offset, and_val)            dwt_modify16bitoffsetreg(dw, addr, offset, and_val, 0)
#define dwt_and_or16bitoffsetreg(dw, addr, offset, and_val, or_val) dwt_modify16bitoffsetreg(dw, addr, offset, and_val, or_val)
#define dwt_set_bit_num_16bit_reg(dw, addr, bit_num)                dwt_modify16bitoffsetreg(dw, addr, 0, (uint16_t)-1, DWT_BIT_MASK(bit_num))
#define dwt_clr_bit_num_16bit_reg(dw, addr, bit_num)                dwt_modify16bitoffsetreg(dw, addr, 0, ~DWT_BIT_MASK(bit_num), 0)

#define dwt_or32bitoffsetreg(dw, addr, offset, or_val)              dwt_modify32bitoffsetreg(dw, addr, offset, (uint32_t)-1, or_val)
#define dwt_and32bitoffsetreg(dw, addr, offset, and_val)            dwt_modify32bitoffsetreg(dw, addr, offset, and_val, 0)
#define dwt_and_or32bitoffsetreg(dw, addr, offset, and_val, or_val) dwt_modify32bitoffsetreg(dw, addr, offset, and_val, or_val)
#define dwt_set_bit_num_32bit_reg(dw, addr, bit_num)                dwt_modify32bitoffsetreg(dw, addr, 0, (uint32_t)-1, DWT_BIT_MASK(bit_num))
#define dwt_clr_bit_num_32bit_reg(dw, addr, bit_num)                dwt_modify32bitoffsetreg(dw, addr, 0, ~DWT_BIT_MASK(bit_num), 0)

// OTP addresses definitions :: See DW3000 Datacheet for calibration parameters OTP addresses
#define LDOTUNELO_ADDRESS (0x04)
#define LDOTUNEHI_ADDRESS (0x05)
#define PARTID_ADDRESS    (0x06)
#define LOTID_ADDRESS     (0x07)
#define VBAT_ADDRESS      (0x08)
#define VTEMP_ADDRESS     (0x09)
#define XTRIM_ADDRESS     (0x1E)
#define OTPREV_ADDRESS    (0x1F)
#define BIAS_TUNE_ADDRESS (0xA)
#define DGC_TUNE_ADDRESS  (0x20)
#define PLL_CC_ADDRESS    (0x35)

/* internal aryphmetic */
#define B20_SIGN_EXTEND_TEST (0x00100000UL)
#define B20_SIGN_EXTEND_MASK (0xFFF00000UL)
#define DRX_CARRIER_INT_LEN  (3)

#define CIA_MANUALLOWERBOUND_TH_64 (0x10) // CIA lower bound threshold values for 64 MHz PRF
#define STSQUAL_THRESH_64          (0.60f)

#define BIT12_SIGN_SHIFT     (3) // Sign the shift number to duplicate the sign bit
#define B12_SIGN_EXTEND_TEST (0x2000UL)
#define B12_SIGN_EXTEND_MASK (0xC000UL)

/* STS Minimum Threshold (STS_MNTH) needs to be adjusted with changing STS length.
 To adjust the STS_MNTH following formula can be used: STS_MNTH = SQRT(X/Y)*default_STS_MNTH
 default_STS_MNTH is 0x10
 X is the length of the STS in units of 8 (i.e. 8 for 64 length, 16 for 128 length etc.)
 Y is either 8 or 16, 8 when no PDOA or PDOA mode 1 and 16 for PDOA mode 3

 The API does not use the formula and the STS_MNTH value is derived from approximation formula as given by get_sts_mnth()
 function. The API here supports STS lengths as listed in: dwt_sts_lengths_e enum, which are: 32, 64, 128, 256, 512, 1024, 2048
 The enum value is used as the index into sts_length_factors array. The array has values which are generated by:
 val = SQRT(stsLength/16)*2048
 */
static const uint16_t sts_length_factors[STS_LEN_SUPPORTED] = { 1024, 1448, 2048, 2896, 4096, 5793, 8192 };

// -------------------------------------------------------------------------------------------------------------------
#define FORCE_CLK_SYS_TX      (1)
#define FORCE_CLK_AUTO        (5)
#define FORCE_SYSCLK_PLL      (2)
#define FORCE_SYSCLK_FOSCDIV4 (1)
#define FORCE_SYSCLK_FOSC     (3)
#define FORCE_CLK_PLL         (2)

/* Fast Access Commands (FAC)
 * only write operation is possible for this mode
 * bit_7=one is W operation, bit_6=zero: FastAccess command, bit_[5..1] addr, bits_0=one: MODE of FastAccess
 */
#define DW3000_SPI_FAC (0 << 6 | 1 << 0)

/* Fast Access Commands with Read/Write support (FACRW)
 * bit_7 is R/W operation, bit_6=zero: FastAccess command, bit_[5..1] addr, bits_0=zero: MODE of FastAccess
 */
#define DW3000_SPI_FACRW (0 << 6 | 0 << 0)

/* Extended Address Mode with Read/Write support (EAMRW)
 * b[0] = bit_7 is R/W operation, bit_6 one = ExtendedAddressMode;
 * b[1] = addr<<2 | (mode&0x3)
 */
#define DW3000_SPI_EAMRW (1 << 6)

// -------------------------------------------------------------------------------------------------------------------
// Internal functions prototypes for controlling and configuring the device
//
static uint8_t dwt_read8bitoffsetreg(dwchip_t *dw, int regFileID, int regOffset);
static uint32_t _dwt_otpread(dwchip_t *dw, uint16_t address);
static void _dwt_otpprogword32(dwchip_t *dw, uint32_t data, uint16_t address);
static void dwt_dw3000_force_clocks(dwchip_t *dw, int clocks);
static uint8_t dwt_dw3000_calcbandwidthadj(dwchip_t *dw, uint16_t target_count);
static int dwt_dw3000_run_pgfcal(dwchip_t *dw);
static int dwt_dw3000_pgf_cal(dwchip_t *dw, int ldoen);
extern void wakeup_device_with_io(void);
static void dwt_dw3000_setplenfine(dwchip_t *dw, uint8_t preambleLength);
static uint16_t dwt_dw3000_getframelength(dwchip_t *dw);
static int dwt_dw3000_check_dev_id(dwchip_t* dw);

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  This function wakeup device by an IO pin. DW3000 SPI_CS or WAKEUP pins can be used for this.
 *         wakeup_device_with_io() which is external to this file and is platform dependant and it should be modified to
 *         toggle the correct pin depending on the HW/MCU connections with DW3000.
 *
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_wakeup_ic(dwchip_t *dw)
{
    (void)dw;
#ifndef WIN32
//    wakeup_device_with_io();
#endif
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function is used to read/write to the DW3000 device registers
 *
 * input parameters:
 * @param dw            - DW3xxx chip descriptor handler.
 * @param recordNumber  - ID of register file or buffer being accessed
 * @param index         - byte index into register file or buffer being accessed
 * @param length        - number of bytes being written
 * @param buffer        - pointer to buffer containing the 'length' bytes to be written
 * @param rw            - DW3000_SPI_WR_BIT/DW3000_SPI_RD_BIT
 *
 * no return value
 */
static void dwt_xfer3000(dwchip_t *dw,
    const uint32_t regFileID, // 0x0, 0x04-0x7F ; 0x10000, 0x10004, 0x10008-0x1007F; 0x20000 etc
    const uint16_t indx, // sub-index, calculated from regFileID 0..0x7F,
    const uint16_t length, uint8_t *buffer, const spi_modes_e mode)
{
//	  __set_PRIMASK(1);
    uint8_t header[2]; // Buffer to compose header in
    uint16_t cnt = 0; // Counter for length of a header

    uint16_t reg_file = 0x1F & ((regFileID + indx) >> 16);
    uint16_t reg_offset = 0x7F & (regFileID + indx);

//    assert(reg_file <= 0x1F);
//    assert(reg_offset <= 0x7F);
//    assert(length < 0x3100);
//    assert(
//        mode == DW3000_SPI_WR_BIT || mode == DW3000_SPI_RD_BIT || mode == DW3000_SPI_AND_OR_8 || mode == DW3000_SPI_AND_OR_16 || mode == DW3000_SPI_AND_OR_32);

    uint16_t addr;
    addr = (reg_file << 9) | (reg_offset << 2);

    header[0] = (uint8_t)((mode | addr) >> 8); // bit7 + addr[4:0] + sub_addr[6:6]
    header[1] = (uint8_t)(addr | (mode & 0x03)); // Extended Address Mode: subaddr[5:0]+ R/W/AND_OR

    if (/*reg_offset == 0 && */ length == 0)
    { /* Fast Access Commands (FAC) */
//        assert(mode == DW3000_SPI_WR_BIT);

        header[0] = (uint8_t)((DW3000_SPI_WR_BIT >> 8) | (regFileID << 1) | DW3000_SPI_FAC);
        cnt = 1;
    }
    else if (reg_offset == 0 /*&& length > 0*/
             && (mode == DW3000_SPI_WR_BIT || mode == DW3000_SPI_RD_BIT))
    { /* Fast Access Commands with Read/Write support (FACRW) */
        header[0] |= DW3000_SPI_FACRW;
        cnt = 1;
    }
    else
    { /* Extended Address Mode with Read/Write support (EAMRW) */
        header[0] |= DW3000_SPI_EAMRW;
        cnt = 2;
    }

    switch (mode)
    {
    case DW3000_SPI_AND_OR_8:
    case DW3000_SPI_AND_OR_16:
    case DW3000_SPI_AND_OR_32:
    case DW3000_SPI_WR_BIT:
    {
        uint8_t crc8 = 0;
        if (LOCAL_DATA(dw)->spicrc != DWT_SPI_CRC_MODE_NO)
        {
            // generate 8 bit CRC
            crc8 = dwt_generatecrc8(header, cnt, 0);
            crc8 = dwt_generatecrc8(buffer, length, crc8);

            // Write it to the SPI
            dw->SPI->writetospiwithcrc(cnt, header, length, buffer, crc8);
        }
        else
        {
            // Write it to the SPI
            dw->SPI->writetospi(cnt, header, length, buffer);
        }
        break;
    }
    case DW3000_SPI_RD_BIT:
    {
        dw->SPI->readfromspi(cnt, header, length, buffer);

        // check that the SPI read has correct CRC-8 byte
        // also don't do for SPICRC_CFG_ID register itself to prevent infinite recursion
        if ((LOCAL_DATA(dw)->spicrc == DWT_SPI_CRC_MODE_WRRD) && (regFileID != SPICRC_CFG_ID))
        {
            uint8_t crc8, dwcrc8;
            // generate 8 bit CRC from the read data
            crc8 = dwt_generatecrc8(header, cnt, 0);
            crc8 = dwt_generatecrc8(buffer, length, crc8);

            // read the CRC that was generated in the DW3000 for the read transaction
            dwcrc8 = dwt_read8bitoffsetreg(dw, SPICRC_CFG_ID, 0);

            // if the two CRC don't match report SPI read error
            // potential problem in callback if it will try to read/write SPI with CRC again.
            if (crc8 != dwcrc8)
            {
                if (dw->callbacks.cbSPIRDErr != NULL)
                    dw->callbacks.cbSPIRDErr();
            }
        }
        break;
    }
    default:
//        while (1)
//            ;
        break;
    }
//    __set_PRIMASK(0);
} // end dwt_xfer3000

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function is used to write to the DW3000 device registers
 *
 * input parameters:
 * @param dw            - DW3xxx chip descriptor handler.
 * @param recordNumber  - ID of register file or buffer being accessed
 * @param index         - byte index into register file or buffer being accessed
 * @param length        - number of bytes being written
 * @param buffer        - pointer to buffer containing the 'length' bytes to be written
 *
 * output parameters
 *
 * no return value
 */
static void dwt_writetodevice(dwchip_t *dw, uint32_t regFileID, uint16_t index, uint16_t length, uint8_t *buffer)
{
    dwt_xfer3000(dw, regFileID, index, length, buffer, DW3000_SPI_WR_BIT);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function is used to read from the DW3000 device registers
 *
 * input parameters
 * @param dw            - DW3xxx chip descriptor handler.
 * @param recordNumber  - ID of register file or buffer being accessed
 * @param index         - byte index into register file or buffer being accessed
 * @param length        - number of bytes being read
 * @param buffer        - pointer to buffer in which to return the read data.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_readfromdevice(dwchip_t *dw, uint32_t regFileID, uint16_t index, uint16_t length, uint8_t *buffer)
{
    dwt_xfer3000(dw, regFileID, index, length, buffer, DW3000_SPI_RD_BIT);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function is used to read 32-bit value from the DW3000 device registers
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param regFileID - ID of register file or buffer being accessed
 * @param regOffset - the index into register file or buffer being accessed
 *
 * output parameters
 *
 * returns 32 bit register value
 */
static uint32_t dwt_read32bitoffsetreg(dwchip_t *dw, int regFileID, int regOffset)
{
    int j;
    uint32_t regval = 0;
    uint8_t buffer[4];

    dwt_readfromdevice(dw, regFileID, regOffset, 4, buffer); // Read 4 bytes (32-bits) register into buffer

    for (j = 3; j >= 0; j--)
    {
        regval = (regval << 8) + buffer[j];
    }

    return (regval);

} // end dwt_read32bitoffsetreg()

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function is used to read 16-bit value from the DW3000 device registers
 *
 * input parameters:
 * @param dw        - DW3xxx chip descriptor handler.
 * @param regFileID - ID of register file or buffer being accessed
 * @param regOffset - the index into register file or buffer being accessed
 *
 * output parameters
 *
 * returns 16 bit register value
 */
static uint16_t dwt_read16bitoffsetreg(dwchip_t *dw, int regFileID, int regOffset)
{
    uint16_t regval = 0;
    uint8_t buffer[2];

    dwt_readfromdevice(dw, regFileID, regOffset, 2, buffer); // Read 2 bytes (16-bits) register into buffer

    regval = ((uint16_t)buffer[1] << 8) + buffer[0];
    return regval;

} // end dwt_read16bitoffsetreg()

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function is used to read an 8-bit value from the DW3000 device registers
 *
 * input parameters:
 * @param dw        - DW3xxx chip descriptor handler.
 * @param regFileID - ID of register file or buffer being accessed
 * @param regOffset - the index into register file or buffer being accessed
 *
 * output parameters
 *
 * returns 8-bit register value
 */
static uint8_t dwt_read8bitoffsetreg(dwchip_t *dw, int regFileID, int regOffset)
{
    uint8_t regval;

    dwt_readfromdevice(dw, regFileID, regOffset, 1, &regval);

    return regval;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function is used to write 32-bit value to the DW3000 device registers
 *
 * input parameters:
 * @param dw        - DW3xxx chip descriptor handler.
 * @param regFileID - ID of register file or buffer being accessed
 * @param regOffset - the index into register file or buffer being accessed
 * @param regval    - the value to write
 *
 * output parameters
 *
 * no return value
 */
static void dwt_write32bitoffsetreg(dwchip_t *dw, int regFileID, int regOffset, uint32_t regval)
{
    int j;
    uint8_t buffer[4];

    for (j = 0; j < 4; j++)
    {
        buffer[j] = (uint8_t)regval;
        regval >>= 8;
    }

    dwt_writetodevice(dw, regFileID, regOffset, 4, buffer);
} // end dwt_write32bitoffsetreg()

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function is used to write 16-bit value to the DW3000 device registers
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param regFileID - ID of register file or buffer being accessed
 * @param regOffset - the index into register file or buffer being accessed
 * @param regval    - the value to write
 *
 * output parameters
 *
 * no return value
 */
static void dwt_write16bitoffsetreg(dwchip_t *dw, int regFileID, int regOffset, uint16_t regval)
{
    uint8_t buffer[2];

    buffer[0] = (uint8_t)regval;
    buffer[1] = regval >> 8;

    dwt_writetodevice(dw, regFileID, regOffset, 2, buffer);
} // end dwt_write16bitoffsetreg()

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function is used to write an 8-bit value to the DW3000 device registers
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param regFileID - ID of register file or buffer being accessed
 * @param regOffset - the index into register file or buffer being accessed
 * @param regval    - the value to write
 *
 * output parameters
 *
 * no return value
 */
static void dwt_write8bitoffsetreg(dwchip_t *dw, int regFileID, int regOffset, uint8_t regval)
{
    dwt_writetodevice(dw, regFileID, regOffset, 1, &regval);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function is used to modify a 32-bit value to the DW3000 device registers
 *
 * input parameters:
 * @param dw        :   DW3xxx chip descriptor handler.
 * @param regFileID :   ID of register file or buffer being accessed
 * @param regOffset :   the index into register file or buffer being accessed
 * @param regval_and:   the value to AND to register
 * @param regval_or :   the value to OR to register
 * @output          :   no return value
 */
static void dwt_modify32bitoffsetreg(dwchip_t *dw, const int regFileID, const int regOffset, const uint32_t _and, const uint32_t _or)
{
    uint8_t buf[8];
    buf[0] = (uint8_t)_and; // &0xFF;
    buf[1] = (uint8_t)(_and >> 8); // &0xFF;
    buf[2] = (uint8_t)(_and >> 16); // &0xFF;
    buf[3] = (uint8_t)(_and >> 24); // &0xFF;
    buf[4] = (uint8_t)_or; // &0xFF;
    buf[5] = (uint8_t)(_or >> 8); // &0xFF;
    buf[6] = (uint8_t)(_or >> 16); // &0xFF;
    buf[7] = (uint8_t)(_or >> 24); // &0xFF;
    dwt_xfer3000(dw, regFileID, regOffset, sizeof(buf), buf, DW3000_SPI_AND_OR_32);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function is used to modify a 16-bit value to the DW3000 device registers
 *
 * input parameters:
 * @param dw        : DW3xxx chip descriptor handler.
 * @param regFileID :   ID of register file or buffer being accessed
 * @param regOffset :   the index into register file or buffer being accessed
 * @param regval_and:   the value to AND to register
 * @param regval_or :   the value to OR to register
 * @output          :   no return value
 */
static void dwt_modify16bitoffsetreg(dwchip_t *dw, const int regFileID, const int regOffset, const uint16_t _and, const uint16_t _or)
{
    uint8_t buf[4];
    buf[0] = (uint8_t)_and; // &0xFF;
    buf[1] = (uint8_t)(_and >> 8); // &0xFF;
    buf[2] = (uint8_t)_or; // &0xFF;
    buf[3] = (uint8_t)(_or >> 8); // &0xFF;
    dwt_xfer3000(dw, regFileID, regOffset, sizeof(buf), buf, DW3000_SPI_AND_OR_16);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function is used to modify a 8-bit value to the DW3000 device registers
 *
 * input parameters:
 * @param dw        : DW3xxx chip descriptor handler.
 * @param regFileID :   ID of register file or buffer being accessed
 * @param regOffset :   the index into register file or buffer being accessed
 * @param regval_and:   the value to AND to register
 * @param regval_or :   the value to OR to register
 * @output          :   no return value
 */
static void dwt_modify8bitoffsetreg(dwchip_t *dw, const int regFileID, const int regOffset, const uint8_t _and, const uint8_t _or)
{
    uint8_t buf[2];
    buf[0] = _and;
    buf[1] = _or;
    dwt_xfer3000(dw, regFileID, regOffset, sizeof(buf), buf, DW3000_SPI_AND_OR_8);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to enable SPI CRC check in DW3000
 *
 * input parameters
 * @param dw       - DW3xxx chip descriptor handler.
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
static void dwt_dw3000_enablespicrccheck(dwchip_t *dw, dwt_spi_crc_mode_e crc_mode, dwt_spierrcb_t spireaderr_cb)
{
    // enable CRC check in DW3000
    if (crc_mode != DWT_SPI_CRC_MODE_NO)
    {
        dwt_or8bitoffsetreg(dw, SYS_CFG_ID, 0, SYS_CFG_SPI_CRC_BIT_MASK);

        // enable CRC generation on SPI read transaction which the DW3000 will store in SPICRC_CFG_ID register
        if (crc_mode == DWT_SPI_CRC_MODE_WRRD)
        {
            dw->callbacks.cbSPIRDErr = spireaderr_cb;
        }
    }
    else
    {
        dwt_and8bitoffsetreg(dw, SYS_CFG_ID, 0, (uint8_t)~SYS_CFG_SPI_CRC_BIT_MASK);
    }
    LOCAL_DATA(dw)->spicrc = crc_mode;
}

/*!
 * @brief
 *
 * input paramaters
 * @param dw - DW3xxx chip descriptor handler.
 */
static void _dwt_prog_ldo_and_bias_tune(dwchip_t *dw)
{
    dwt_or16bitoffsetreg(dw, OTP_CFG_ID, 0, LDO_BIAS_KICK);
    dwt_and_or16bitoffsetreg(dw, BIAS_CTRL_ID, 0, (uint16_t)~BIAS_CTRL_BIAS_BIT_MASK, LOCAL_DATA(dw)->bias_tune);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function is a static function used to 'kick' the desired operating parameter set (OPS) table upon wakeup from sleep.
 *        It will load the required OPS table configuration based upon what OPS table was set to be used in dwt_configure().
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * no return value
 */
static void _dwt_kick_ops_table_on_wakeup(dwchip_t *dw)
{
    /* Restore OPS table config and kick. */
    /* Correct sleep mode should be set by dwt_configure() */

    /* Using the mask of all available OPS table options, check for OPS table options in the sleep mode mask */
    switch (LOCAL_DATA(dw)->sleep_mode & (DWT_ALT_OPS | DWT_SEL_OPS0 | DWT_SEL_OPS1 | DWT_SEL_OPS2 | DWT_SEL_OPS3))
    {
    /* If preamble length >= 256 and set by dwt_configure(), the OPS table should be kicked off like so upon wakeup. */
    case (DWT_ALT_OPS | DWT_SEL_OPS0):
        dwt_modify32bitoffsetreg(dw, OTP_CFG_ID, 0, ~(OTP_CFG_OPS_ID_BIT_MASK), DWT_OPSET_LONG | OTP_CFG_OPS_KICK_BIT_MASK);
        break;
        /* If SCP mode is enabled by dwt_configure(), the OPS table should be kicked off like so upon wakeup. */
    case (DWT_ALT_OPS | DWT_SEL_OPS1):
        dwt_modify32bitoffsetreg(dw, OTP_CFG_ID, 0, ~(OTP_CFG_OPS_ID_BIT_MASK), DWT_OPSET_SCP | OTP_CFG_OPS_KICK_BIT_MASK);
        break;
    default:
        break;
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function is a static function used to 'kick' the DGC upon wakeup from sleep. It will load the
 *        required DGC configuration from OTP based upon what channel was set to be used in dwt_configure().
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param channel - specifies the operating channel (e.g. 5 or 9)
 *
 * output parameters
 *
 * no return value
 */
static void _dwt_kick_dgc_on_wakeup(dwchip_t *dw, int8_t channel)
{
    /* The DGC_SEL bit must be set to '0' for channel 5 and '1' for channel 9 */
    if (channel == 5)
    {
        dwt_modify32bitoffsetreg(dw, OTP_CFG_ID, 0, ~(OTP_CFG_DGC_SEL_BIT_MASK), (DWT_DGC_SEL_CH5 << OTP_CFG_DGC_SEL_BIT_OFFSET) | OTP_CFG_DGC_KICK_BIT_MASK);
    }
    else if (channel == 9)
    {
        dwt_modify32bitoffsetreg(dw, OTP_CFG_ID, 0, ~(OTP_CFG_DGC_SEL_BIT_MASK), (DWT_DGC_SEL_CH9 << OTP_CFG_DGC_SEL_BIT_OFFSET) | OTP_CFG_DGC_KICK_BIT_MASK);
    }
}

static void _dwt_localstruct_init(dwt_local_data_t *data)
{
    data->dblbuffon = DBL_BUFF_OFF; // Double buffer mode off by default / clear the flag
    data->sleep_mode = DWT_RUNSAR; // Configure RUN_SAR on wake by default as it is needed when running PGF_CAL
    data->spicrc = DWT_SPI_CRC_MODE_NO;
    data->stsconfig = DWT_STS_MODE_OFF; // STS off
    data->channel = 0;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function initialises the DW3000 transceiver:
 * it reads its DEV_ID register (address 0x00) to verify the IC is one supported
 * by this software (e.g. DW3000 32-bit device ID value is 0xDECA03xx).  Then it
 * does any initial once only device configurations needed for use and initialises
 * as necessary any static data items belonging to this low-level driver.
 *
 * NOTES:
 * 1.it also reads and applies LDO and BIAS tune and crystal trim values from OTP memory
 * 2.it is assumed this function is called after a reset or on power up of the DW3000
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param mode - mask which defines which OTP values to read.
 *
 * output parameters
 *
 * returns DWT_SUCCESS for success, or DWT_ERROR for error
 */
static int dwt_dw3000_initialise(dwchip_t *dw, int mode)
{
    uint32_t ldo_tune_lo;
    uint32_t ldo_tune_hi;
    uint32_t pll_coarse_code;

    if (dw->priv == NULL) {
        dw->priv = malloc(sizeof(dwt_local_data_t));
    }
    dwt_local_data_t *pdw3000local = (dwt_local_data_t *)dw->priv;    

    _dwt_localstruct_init(pdw3000local);

    pdw3000local->vBatP = 0;
    pdw3000local->tempP = 0;

    // Read LDO_TUNE and BIAS_TUNE from OTP
    ldo_tune_lo = _dwt_otpread(dw, LDOTUNELO_ADDRESS);
    ldo_tune_hi = _dwt_otpread(dw, LDOTUNEHI_ADDRESS);
    pdw3000local->bias_tune = (_dwt_otpread(dw, BIAS_TUNE_ADDRESS) >> 16) & BIAS_CTRL_BIAS_BIT_MASK;

    if ((ldo_tune_lo != 0) && (ldo_tune_hi != 0) && (pdw3000local->bias_tune != 0))
    {
        _dwt_prog_ldo_and_bias_tune(dw);
    }

    // Read DGC_CFG from OTP
    if (_dwt_otpread(dw, DGC_TUNE_ADDRESS) == DWT_DGC_CFG0)
    {
        pdw3000local->dgc_otp_set = DWT_DGC_LOAD_FROM_OTP;
    }
    else
    {
        pdw3000local->dgc_otp_set = DWT_DGC_LOAD_FROM_SW;
    }

    // Load Part and Lot ID from OTP
    if (mode & DWT_READ_OTP_PID)
    {
        pdw3000local->partID = _dwt_otpread(dw, PARTID_ADDRESS);
    }

    if (mode & DWT_READ_OTP_LID)
    {
        pdw3000local->lotID = _dwt_otpread(dw, LOTID_ADDRESS);
    }

    if (mode & DWT_READ_OTP_BAT)
    {
        //We save three voltage levels in OTP during production testing:
        // [7:0] = Vbat @ 1.62V
        // [15:8] = Vbat @ 3.6V
        // [23:16] = Vbat @ 3.0V
        pdw3000local->vBatP = (uint8_t)(_dwt_otpread(dw, VBAT_ADDRESS) >> 16);
    }

    if (mode & DWT_READ_OTP_TMP)
    {
        pdw3000local->tempP = (uint8_t)_dwt_otpread(dw, VTEMP_ADDRESS);
    }

    // if the reference temperature has not been programmed in OTP (early eng samples) set to default value
    if (pdw3000local->tempP == 0)
    {
        pdw3000local->tempP = 0x85; //@temp of 22 deg
    }

    // if the reference voltage has not been programmed in OTP (early eng samples) set to default value
    if (pdw3000local->vBatP == 0)
    {
        pdw3000local->vBatP = 0x74; //@Vref of 3.0V
    }

    pdw3000local->otprev = (uint8_t)_dwt_otpread(dw, OTPREV_ADDRESS);

    pdw3000local->init_xtrim = _dwt_otpread(dw, XTRIM_ADDRESS) & XTAL_TRIM_BIT_MASK;
    if (pdw3000local->init_xtrim == 0)
    {
        // set the default value
        pdw3000local->init_xtrim = DEFAULT_XTAL_TRIM;
    }
    dwt_write8bitoffsetreg(dw, XTAL_ID, 0, pdw3000local->init_xtrim);

    pll_coarse_code = _dwt_otpread(dw, PLL_CC_ADDRESS);
    if (pll_coarse_code != 0)
    {
        dwt_write32bitoffsetreg(dw, PLL_COARSE_CODE_ID, 0, pll_coarse_code);
    }

    return DWT_SUCCESS;

} // end dwt_initialise()

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function can place DW3000 into IDLE/IDLE_PLL or IDLE_RC mode when it is not actively in TX or RX.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param state - DWT_DW_IDLE (1) to put DW3000 into IDLE/IDLE_PLL state; DWT_DW_INIT (0) to put DW3000 into INIT_RC state;
 *                DWT_DW_IDLE_RC (2) to put DW3000 into IDLE_RC state.
 *
 * output parameters none
 *
 * no return value
 */
static void dwt_dw3000_setdwstate(dwchip_t *dw, int state)
{
    // Set the auto INIT2IDLE bit so that DW3000 enters IDLE mode before switching clocks to system_PLL
    if (state == DWT_DW_IDLE)
    // NOTE: PLL should be configured prior to this, and the device should be in IDLE_RC (if the PLL does not lock device will remain in IDLE_RC)
    {
        // switch clock to auto - if coming here from INIT_RC the clock will be FOSC/4, need to switch to auto prior to setting auto INIT2IDLE bit
        dwt_dw3000_force_clocks(dw, FORCE_CLK_AUTO);
        dwt_or32bitoffsetreg(dw, PLL_CAL_ID, 0, PLL_CAL_PLL_CAL_EN_BIT_MASK | PLL_CAL_PLL_USE_OLD_BIT_MASK);
        dwt_or8bitoffsetreg(dw, SEQ_CTRL_ID, 0x01, SEQ_CTRL_AINIT2IDLE_BIT_MASK >> 8);
    }
    else if (state == DWT_DW_IDLE_RC) // Change state to IDLE_RC and clear auto INIT2IDLE bit
    {
        // switch clock to FOSC
        dwt_or8bitoffsetreg(dw, CLK_CTRL_ID, 0, FORCE_SYSCLK_FOSC);
        // clear the auto INIT2IDLE bit and set FORCE2INIT
        dwt_modify32bitoffsetreg(dw, SEQ_CTRL_ID, 0x0, (uint32_t)~SEQ_CTRL_AINIT2IDLE_BIT_MASK, SEQ_CTRL_FORCE2INIT_BIT_MASK);
        // clear force bits (device will stay in IDLE_RC)
        dwt_and8bitoffsetreg(dw, SEQ_CTRL_ID, 0x2, (uint8_t) ~(SEQ_CTRL_FORCE2INIT_BIT_MASK >> 16));
        // switch clock to auto
        dwt_dw3000_force_clocks(dw, FORCE_CLK_AUTO);
    }
    else
    // NOTE: the SPI rate needs to be <= 7MHz as device is switching to INIT_RC state
    {
        dwt_or8bitoffsetreg(dw, CLK_CTRL_ID, 0, FORCE_SYSCLK_FOSCDIV4);
        // clear the auto INIT2IDLE bit and set FORCE2INIT
        dwt_modify32bitoffsetreg(dw, SEQ_CTRL_ID, 0x0, (uint32_t)~SEQ_CTRL_AINIT2IDLE_BIT_MASK, SEQ_CTRL_FORCE2INIT_BIT_MASK);
        dwt_and8bitoffsetreg(dw, SEQ_CTRL_ID, 0x2, (uint8_t) ~(SEQ_CTRL_FORCE2INIT_BIT_MASK >> 16));
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to enable GPIO clocks. The clocks are needed to ensure correct GPIO operation
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_enablegpioclocks(dwchip_t *dw)
{
    dwt_or32bitoffsetreg(dw, CLK_CTRL_ID, 0, CLK_CTRL_GPIO_CLK_EN_BIT_MASK);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to return the read OTP revision
 *
 * NOTE: dwt_initialise() must be called prior to this function so that it can return a relevant value.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * returns the read OTP revision value
 */
static uint8_t dwt_dw3000_otprevision(dwchip_t *dw)
{
    return LOCAL_DATA(dw)->otprev;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function enables/disables the fine grain TX sequencing
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param enable - 1 to enable fine grain TX sequencing, 0 to disable it.
 *
 * output parameters none
 *
 * no return value
 */
static void dwt_dw3000_setfinegraintxseq(dwchip_t *dw, int enable)
{
    if (enable)
    {
        dwt_write32bitoffsetreg(dw, PWR_UP_TIMES_TXFINESEQ_ID, 2, PMSC_TXFINESEQ_ENABLE);
    }
    else
    {
        dwt_write32bitoffsetreg(dw, PWR_UP_TIMES_TXFINESEQ_ID, 2, PMSC_TXFINESEQ_DISABLE);
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to enable GPIO for external LNA or PA functionality - HW dependent, consult the DW3000 User Manual.
 *        This can also be used for debug as enabling TX and RX GPIOs is quite handy to monitor DW3000's activity.
 *
 * NOTE: Enabling PA functionality requires that fine grain TX sequencing is deactivated. This can be done using
 *       dwt_setfinegraintxseq().
 *
 * input parameters
 * @param dw     - DW3xxx chip descriptor handler.
 * @param lna_pa - bit field: bit 0 if set will enable LNA functionality,
 *                          : bit 1 if set will enable PA functionality,
 *                          : to disable LNA/PA set the bits to 0
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_setlnapamode(dwchip_t *dw, int lna_pa)
{
    uint32_t gpio_mode = dwt_read32bitreg(dw, GPIO_MODE_ID);
    // clear GPIO 4, 5, 6, configuration
    gpio_mode &= (~(GPIO_MODE_MSGP0_MODE_BIT_MASK | GPIO_MODE_MSGP1_MODE_BIT_MASK | GPIO_MODE_MSGP4_MODE_BIT_MASK | GPIO_MODE_MSGP5_MODE_BIT_MASK
                    | GPIO_MODE_MSGP6_MODE_BIT_MASK));
    if (lna_pa & DWT_LNA_ENABLE)
    {
        gpio_mode |= GPIO_PIN6_EXTRX;
    }
    if (lna_pa & DWT_PA_ENABLE)
    {
        gpio_mode |= (GPIO_PIN4_EXTDA | GPIO_PIN5_EXTTX);
    }
    if (lna_pa & DWT_TXRX_EN)
    {
        gpio_mode |= (GPIO_PIN0_EXTTXE | GPIO_PIN1_EXTRXE);
    }
    dwt_write32bitreg(dw, GPIO_MODE_ID, gpio_mode);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to configure GPIO function
 *
 * input parameters
 * @param dw   - DW3xxx chip descriptor handler.
 * @param mode - the GPIO function to set
 * @param mode - the GPIO function to set
 * @param mask - the GPIO to set, e.g. mask = 0x7, mode = 0x1 will set GPIO0 to LED control operation.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_setgpiomode(dwchip_t *dw, uint32_t mode, uint32_t mask)
{
    uint32_t gpio_mode = dwt_read32bitreg(dw, GPIO_MODE_ID);

    gpio_mode &= ~mask; // clear GPIOs which have been specified by the mask
    gpio_mode |= mode; // set GPIOs mode as specified

    /*Set mode to GPIOs */
    dwt_write32bitoffsetreg(dw, GPIO_MODE_ID, 0, gpio_mode);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to configure the GPIOs as inputs or outputs, default is input == 1
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param in_out - if corresponding GPIO bit is set to 1 then it is input, otherwise it is output
 *               - GPIO 0 = bit 0, GPIO 1 = bit 1 etc...
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_setgpiodir(dwchip_t *dw, uint16_t in_out)
{
    /*Set GPIOs direction*/
    dwt_write16bitoffsetreg(dw, GPIO_DIR_ID, 0, in_out);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to set output value on GPIOs that have been configured for output via dwt_setgpiodir() API
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param value - Logic value to set the GPIO
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_setgpiovalue(dwchip_t *dw, uint16_t value)
{
    /* Set output level for output pin to low. */
    dwt_write16bitoffsetreg(dw, GPIO_OUT_ID, 0, value);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the raw value of the GPIO pins.
 *        It is presumed that functions such as dwt_setgpiomode(), dwt_setgpiovalue() and dwt_setgpiodir() are called before this function.
 *
 * input parameters
 * @param dw   - DW3xxx chip descriptor handler.
 *
 * returns a uint16_t value that holds the value read on the GPIO pins.
 */
static uint16_t dwt_dw3000_readgpiovalue(dwchip_t *dw)
{
    return dwt_read16bitoffsetreg(dw, GPIO_RAW_ID, 0);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief Returns the PG delay value of the TX
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * returns uint8_t
 */
static uint8_t dwt_dw3000_readpgdelay(dwchip_t *dw)
{
    return dwt_read8bitoffsetreg(dw, TX_CTRL_HI_ID, 0);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to return the read V measured @ 3.0 V value recorded in OTP address 0x8 (VBAT_ADDRESS)
 *
 * NOTE: dwt_initialise() must be called prior to this function so that it can return a relevant value.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * returns the 8 bit V bat value as programmed in the factory
 */
static uint8_t dwt_dw3000_geticrefvolt(dwchip_t *dw)
{
    return LOCAL_DATA(dw)->vBatP;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to return the read T measured @ 22 C value recorded in OTP address 0x9 (VTEMP_ADDRESS)
 *
 * NOTE: dwt_initialise() must be called prior to this function so that it can return a relevant value.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * returns the 8 bit V temp value as programmed in the factory
 */
static uint8_t dwt_dw3000_geticreftemp(dwchip_t *dw)
{
    return LOCAL_DATA(dw)->tempP;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to return the read part ID of the device
 *
 * NOTE: dwt_initialise() must be called prior to this function so that it can return a relevant value.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * returns the 32 bit part ID value as programmed in the factory
 */
static uint32_t dwt_dw3000_getpartid(dwchip_t *dw)
{
    return LOCAL_DATA(dw)->partID;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to return the read lot ID of the device
 *
 * NOTE: dwt_initialise() must be called prior to this function so that it can return a relevant value.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * returns the 32 bit lot ID value as programmed in the factory
 */
static uint32_t dwt_dw3000_getlotid(dwchip_t *dw)
{
    return LOCAL_DATA(dw)->lotID;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function provides the API for the configuration of the TX spectrum
 * including the power and pulse generator delay. The input is a pointer to the data structure
 * of type dwt_txconfig_t that holds all the configurable items.
 *
 * input parameters
 * @param dw        -   DW3xxx chip descriptor handler.
 * @param config    -   pointer to the txrf configuration structure, which contains the tx rf config data
 *                      If config->PGcount == 0 the PGdelay value will be used, else the PG calibration will run
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_configuretxrf(dwchip_t *dw, dwt_txconfig_t *config)
{
    if (config->PGcount == 0)
    {
        // Configure RF TX PG_DELAY
        dwt_write8bitoffsetreg(dw, TX_CTRL_HI_ID, 0, config->PGdly);
    }
    else
    {
        dwt_dw3000_calcbandwidthadj(dw, config->PGcount);
    }

    // Configure TX power
    dwt_write32bitreg(dw, TX_POWER_ID, config->power);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function configures the STS AES 128 bit key value.
 * the default value is [31:00]c9a375fa,
 *                      [63:32]8df43a20,
 *                      [95:64]b5e5a4ed,
 *                     [127:96]0738123b
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param pStsKey - the pointer to the structure of dwt_sts_cp_key_t type, which holds the AES128 key value to generate STS
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_configurestskey(dwchip_t *dw, dwt_sts_cp_key_t *pStsKey)
{
    dwt_write32bitreg(dw, STS_KEY0_ID, pStsKey->key0);
    dwt_write32bitreg(dw, STS_KEY1_ID, pStsKey->key1);
    dwt_write32bitreg(dw, STS_KEY2_ID, pStsKey->key2);
    dwt_write32bitreg(dw, STS_KEY3_ID, pStsKey->key3);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function configures the STS AES 128 bit initial value, the default value is 1, i.e. DW3000 reset value is 1.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param pStsIv - the pointer to the structure of dwt_sts_cp_iv_t type, which holds the IV value to generate STS
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_configurestsiv(dwchip_t *dw, dwt_sts_cp_iv_t *pStsIv)
{
    dwt_write32bitreg(dw, STS_IV0_ID, pStsIv->iv0);
    dwt_write32bitreg(dw, STS_IV1_ID, pStsIv->iv1);
    dwt_write32bitreg(dw, STS_IV2_ID, pStsIv->iv2);
    dwt_write32bitreg(dw, STS_IV3_ID, pStsIv->iv3);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function re-loads the STS initial value
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_configurestsloadiv(dwchip_t *dw)
{
    dwt_or8bitoffsetreg(dw, STS_CTRL_ID, 0, STS_CTRL_LOAD_IV_BIT_MASK);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 */
static uint16_t get_sts_mnth(uint16_t cipher, uint8_t threshold, uint8_t shift_val)
{
    uint32_t value;
    uint16_t mod_val;

    value = cipher * (uint32_t)threshold;
    if (shift_val == 3)
    {
        value *= SQRT_FACTOR; // Factor to sqrt(2)
        value >>= SQRT_SHIFT_VAL;
    }

    mod_val = value % MOD_VALUE + HALF_MOD;
    value >>= SHIFT_VALUE;
    /* Check if modulo greater than MOD_VALUE, if yes add 1 */
    if (mod_val >= MOD_VALUE)
        value += 1;

    return (uint16_t)value;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function sets the default values of the lookup tables depending on the channel selected.
 *
 * input parameters
 * @param[in] dw - DW3xxx chip descriptor handler.
 * @param[in] channel - Channel that the device will be transmitting/receiving on.
 *
 * no return value
 */
static void dwt_dw3000_configmrxlut(dwchip_t *dw, int channel)
{
    uint32_t lut0, lut1, lut2, lut3, lut4, lut5, lut6 = 0;

    if (channel == 5)
    {
        lut0 = (uint32_t)CH5_DGC_LUT_0;
        lut1 = (uint32_t)CH5_DGC_LUT_1;
        lut2 = (uint32_t)CH5_DGC_LUT_2;
        lut3 = (uint32_t)CH5_DGC_LUT_3;
        lut4 = (uint32_t)CH5_DGC_LUT_4;
        lut5 = (uint32_t)CH5_DGC_LUT_5;
        lut6 = (uint32_t)CH5_DGC_LUT_6;
    }
    else
    {
        lut0 = (uint32_t)CH9_DGC_LUT_0;
        lut1 = (uint32_t)CH9_DGC_LUT_1;
        lut2 = (uint32_t)CH9_DGC_LUT_2;
        lut3 = (uint32_t)CH9_DGC_LUT_3;
        lut4 = (uint32_t)CH9_DGC_LUT_4;
        lut5 = (uint32_t)CH9_DGC_LUT_5;
        lut6 = (uint32_t)CH9_DGC_LUT_6;
    }
    dwt_write32bitoffsetreg(dw, DGC_LUT_0_CFG_ID, 0x0, lut0);
    dwt_write32bitoffsetreg(dw, DGC_LUT_1_CFG_ID, 0x0, lut1);
    dwt_write32bitoffsetreg(dw, DGC_LUT_2_CFG_ID, 0x0, lut2);
    dwt_write32bitoffsetreg(dw, DGC_LUT_3_CFG_ID, 0x0, lut3);
    dwt_write32bitoffsetreg(dw, DGC_LUT_4_CFG_ID, 0x0, lut4);
    dwt_write32bitoffsetreg(dw, DGC_LUT_5_CFG_ID, 0x0, lut5);
    dwt_write32bitoffsetreg(dw, DGC_LUT_6_CFG_ID, 0x0, lut6);
    dwt_write32bitoffsetreg(dw, DGC_CFG0_ID, 0x0, DWT_DGC_CFG0);
    dwt_write32bitoffsetreg(dw, DGC_CFG1_ID, 0x0, DWT_DGC_CFG1);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function needs to be called after device is woken up from DEEPSLEEP/SLEEP state, to restore the
 * configuration which has not been automatically restored from AON
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * return DWT_SUCCESS
 */
static void dwt_dw3000_restoreconfig(dwchip_t *dw)
{
    uint8_t channel = 5;
    uint16_t chan_ctrl;

    if (LOCAL_DATA(dw)->bias_tune != 0)
    {
        _dwt_prog_ldo_and_bias_tune(dw);
    }
    dwt_write8bitoffsetreg(dw, LDO_RLOAD_ID, 1, LDO_RLOAD_VAL_B1);
    /*Restoring indirect access register B configuration as this is not preserved when device is in DEEPSLEEP/SLEEP state.
     * Indirect access register B is configured to point to the "Double buffer diagnostic SET 2"*/
    dwt_write32bitreg(dw, INDIRECT_ADDR_B_ID, (BUF1_RX_FINFO >> 16));
    dwt_write32bitreg(dw, ADDR_OFFSET_B_ID, BUF1_RX_FINFO & 0xffff);

    /* Restore OPS table configuration */
    _dwt_kick_ops_table_on_wakeup(dw);

    chan_ctrl = dwt_read16bitoffsetreg(dw, CHAN_CTRL_ID, 0);

    // assume RX code is the same as TX (e.g. we will not RX on 16 MHz or SCP and TX on 64 MHz)
    // only enable DGC for PRF 64
    if ((((chan_ctrl  & CHAN_CTRL_TX_PCODE_BIT_MASK) >> CHAN_CTRL_TX_PCODE_BIT_OFFSET) >= 9)
        && (((chan_ctrl & CHAN_CTRL_TX_PCODE_BIT_MASK) >> CHAN_CTRL_TX_PCODE_BIT_OFFSET) <= 24))
    {
        if (chan_ctrl & 0x1)
        {
            channel = 9;
        }

        /* If the OTP has DGC info programmed into it, do a manual kick from OTP. */
        if (LOCAL_DATA(dw)->dgc_otp_set == DWT_DGC_LOAD_FROM_OTP)
        {
            _dwt_kick_dgc_on_wakeup(dw, channel);
        }
        /* Else we manually program hard-coded values into the DGC registers. */
        else
        {
            dwt_dw3000_configmrxlut(dw, channel);
        }
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function configures STS mode: e.g. DWT_STS_MODE_OFF, DWT_STS_MODE_1 etc
 * The dwt_configure should be called prior to this to configure other parameters
 *
 * input parameters
 * @param dw         -   DW3xxx chip descriptor handler.
 * @param stsMode    -   e.g. DWT_STS_MODE_OFF, DWT_STS_MODE_1 etc.
 *
 * return DWT_SUCCESS
 *
 */
static void dwt_dw3000_configurestsmode(dwchip_t *dw, uint8_t stsMode)
{
    LOCAL_DATA(dw)->stsconfig = stsMode;

    /////////////////////////////////////////////////////////////////////////
    // SYS_CFG
    // clear the PHR Mode, PHR Rate, STS Protocol, SDC, PDOA Mode,
    // then set the relevant bits according to configuration of the PHR Mode, PHR Rate, STS Protocol, SDC, PDOA Mode,
    dwt_modify32bitoffsetreg(dw, SYS_CFG_ID, 0, ( ~(SYS_CFG_CP_SPC_BIT_MASK | SYS_CFG_CP_SDC_BIT_MASK) ) | 0xffff0000,
        ((uint16_t)stsMode & DWT_STS_CONFIG_MASK) << SYS_CFG_CP_SPC_BIT_OFFSET);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function provides the main API for the configuration of the
 * DW3000 and this low-level driver.  The input is a pointer to the data structure
 * of type dwt_config_t that holds all the configurable items.
 * The dwt_config_t structure shows which ones are supported
 *
 * input parameters
 * @param dw        -   DW3xxx chip descriptor handler.
 * @param config    -   pointer to the configuration structure, which contains the device configuration data.
 *
 * return DWT_SUCCESS or DWT_ERROR
 * Note: If the RX calibration routine fails the device receiver performance will be severely affected,
 * the application should reset device and try again
 *
 */
static int dwt_dw3000_configure(dwchip_t *dw, dwt_config_t *config)
{
    uint8_t chan = config->chan, cnt, flag;
    uint32_t temp;
    uint8_t scp = ((config->rxCode > 24) || (config->txCode > 24)) ? 1 : 0;
    uint8_t mode = (config->phrMode == DWT_PHRMODE_EXT) ? SYS_CFG_PHR_MODE_BIT_MASK : 0;
    uint16_t sts_len;
    int error = DWT_SUCCESS;
#if DEBUG_PRINT
    printf("dwt_configure=PAC>%d:BR>%d:PC>%d:PL>%d:CH>%d:CPMode>%d:CPLen>%d:PDOA>%d\n", config->rxPAC, config->dataRate, config->rxCode, config->txPreambLength,
        config->chan, config->stsMode, config->stsLength, config->pdoaMode);
#endif

#ifdef DWT_API_ERROR_CHECK
//    assert((config->dataRate == DWT_BR_6M8) || (config->dataRate == DWT_BR_850K));
//    assert(config->rxPAC <= DWT_PAC4);
//    assert((chan == 5) || (chan == 9));
//    assert((config->txPreambLength == DWT_PLEN_32) || (config->txPreambLength == DWT_PLEN_64) || (config->txPreambLength == DWT_PLEN_72)
//           || (config->txPreambLength == DWT_PLEN_128) || (config->txPreambLength == DWT_PLEN_256) || (config->txPreambLength == DWT_PLEN_512)
//           || (config->txPreambLength == DWT_PLEN_1024) || (config->txPreambLength == DWT_PLEN_1536) || (config->txPreambLength == DWT_PLEN_2048)
//           || (config->txPreambLength == DWT_PLEN_4096));
//    assert((config->phrMode == DWT_PHRMODE_STD) || (config->phrMode == DWT_PHRMODE_EXT));
//    assert((config->phrRate == DWT_PHRRATE_STD) || (config->phrRate == DWT_PHRRATE_DTA));
//    assert((config->pdoaMode == DWT_PDOA_M0) || (config->pdoaMode == DWT_PDOA_M1) || (config->pdoaMode == DWT_PDOA_M3));
//    assert(((config->stsMode & DWT_STS_CONFIG_MASK) == DWT_STS_MODE_OFF) || ((config->stsMode & DWT_STS_CONFIG_MASK) == DWT_STS_MODE_1)
//           || ((config->stsMode & DWT_STS_CONFIG_MASK) == DWT_STS_MODE_2) || ((config->stsMode & DWT_STS_CONFIG_MASK) == DWT_STS_MODE_ND)
//           || ((config->stsMode & DWT_STS_CONFIG_MASK) == DWT_STS_MODE_SDC) || ((config->stsMode & DWT_STS_CONFIG_MASK) == (DWT_STS_MODE_1 | DWT_STS_MODE_SDC))
//           || ((config->stsMode & DWT_STS_CONFIG_MASK) == (DWT_STS_MODE_2 | DWT_STS_MODE_SDC))
//           || ((config->stsMode & DWT_STS_CONFIG_MASK) == (DWT_STS_MODE_ND | DWT_STS_MODE_SDC))
//           || ((config->stsMode & DWT_STS_CONFIG_MASK) == DWT_STS_CONFIG_MASK));
#endif
    int preamble_len;

    switch (config->txPreambLength)
    {
    case DWT_PLEN_32:
        preamble_len = 32;
        break;
    case DWT_PLEN_64:
        preamble_len = 64;
        break;
    case DWT_PLEN_72:
        preamble_len = 72;
        break;
    case DWT_PLEN_128:
        preamble_len = 128;
        break;
    default:
        preamble_len = 256;
        break;
    }

    LOCAL_DATA(dw)->sleep_mode &= (~(DWT_ALT_OPS | DWT_SEL_OPS3)); // clear the sleep mode ALT_OPS bit
    LOCAL_DATA(dw)->longFrames = config->phrMode;
    sts_len = GET_STS_REG_SET_VALUE((uint16_t)(config->stsLength));
    LOCAL_DATA(dw)->ststhreshold = (int16_t)((((uint32_t)sts_len) * 8) * STSQUAL_THRESH_64);
    LOCAL_DATA(dw)->stsconfig = config->stsMode;

    /////////////////////////////////////////////////////////////////////////
    // SYS_CFG
    // clear the PHR Mode, PHR Rate, STS Protocol, SDC, PDOA Mode,
    // then set the relevant bits according to configuration of the PHR Mode, PHR Rate, STS Protocol, SDC, PDOA Mode,
    dwt_modify32bitoffsetreg(dw, SYS_CFG_ID, 0,
        ~(SYS_CFG_PHR_MODE_BIT_MASK | SYS_CFG_PHR_6M8_BIT_MASK | SYS_CFG_CP_SPC_BIT_MASK | SYS_CFG_PDOA_MODE_BIT_MASK | SYS_CFG_CP_SDC_BIT_MASK),
        ((uint32_t)config->pdoaMode) << SYS_CFG_PDOA_MODE_BIT_OFFSET | ((uint16_t)config->stsMode & DWT_STS_CONFIG_MASK) << SYS_CFG_CP_SPC_BIT_OFFSET
            | (SYS_CFG_PHR_6M8_BIT_MASK & ((uint32_t)config->phrRate << SYS_CFG_PHR_6M8_BIT_OFFSET)) | mode);

    if (scp)
    {
        // configure OPS tables for SCP mode
        LOCAL_DATA(dw)->sleep_mode |= DWT_ALT_OPS | DWT_SEL_OPS1; // configure correct OPS table is kicked on wakeup
        dwt_modify32bitoffsetreg(dw, OTP_CFG_ID, 0, ~(OTP_CFG_OPS_ID_BIT_MASK), DWT_OPSET_SCP | OTP_CFG_OPS_KICK_BIT_MASK);

        dwt_write32bitoffsetreg(dw, IP_CONFIG_LO_ID, 0, IP_CONFIG_LO_SCP); // Set this if Ipatov analysis is used in SCP mode
        dwt_write32bitoffsetreg(dw, IP_CONFIG_HI_ID, 0, IP_CONFIG_HI_SCP);

        dwt_write32bitoffsetreg(dw, STS_CONFIG_LO_ID, 0, STS_CONFIG_LO_SCP);
        dwt_write8bitoffsetreg(dw, STS_CONFIG_HI_ID, 0, STS_CONFIG_HI_SCP);
    }
    else //
    {
        uint16_t sts_mnth;
        if (config->stsMode != DWT_STS_MODE_OFF)
        {

            // configure CIA STS lower bound
            if ((config->pdoaMode == DWT_PDOA_M1) || (config->pdoaMode == DWT_PDOA_M0))
            {
                // In PDOA mode 1, number of accumulated symbols is the whole length of the STS
                sts_mnth = get_sts_mnth(sts_length_factors[(uint8_t)(config->stsLength)], CIA_MANUALLOWERBOUND_TH_64, 3);
            }
            else
            {
                // In PDOA mode 3 number of accumulated symbols is half of the length of STS symbols
                sts_mnth = get_sts_mnth(sts_length_factors[(uint8_t)(config->stsLength)], CIA_MANUALLOWERBOUND_TH_64, 4);
            }

            preamble_len += (sts_len)*8;

            dwt_modify16bitoffsetreg(dw, STS_CONFIG_LO_ID, 2, (uint16_t) ~(STS_CONFIG_LO_STS_MAN_TH_BIT_MASK >> 16), sts_mnth & 0x7F);
        }

        dwt_write8bitoffsetreg(dw, STS_CONFIG_HI_ID, 0, STS_CONFIG_HI_RES);

        // configure OPS tables for non-SCP mode
        if (preamble_len >= 256)
        {
            LOCAL_DATA(dw)->sleep_mode |= DWT_ALT_OPS | DWT_SEL_OPS0;
            dwt_modify16bitoffsetreg(dw, OTP_CFG_ID, 0, (uint16_t) ~(OTP_CFG_OPS_ID_BIT_MASK), DWT_OPSET_LONG | OTP_CFG_OPS_KICK_BIT_MASK);
        }
        else
        {
            dwt_modify16bitoffsetreg(dw, OTP_CFG_ID, 0, (uint16_t) ~(OTP_CFG_OPS_ID_BIT_MASK), DWT_OPSET_SHORT | OTP_CFG_OPS_KICK_BIT_MASK);
        }
    }

    dwt_modify8bitoffsetreg(dw, DTUNE0_ID, 0, (uint8_t)~DTUNE0_PRE_PAC_SYM_BIT_MASK, config->rxPAC);

    /* Disable STS CMF. */
    dwt_modify8bitoffsetreg(dw, DTUNE0_ID, 0, (uint8_t)~DTUNE0_DT0B4_BIT_MASK, 0x0);

    dwt_write8bitoffsetreg(dw, STS_CFG0_ID, 0, sts_len - 1); /*Starts from 0 that is why -1*/

    if (config->txPreambLength == DWT_PLEN_72)
    {
        // value 8 sets fine preamble length to 72 symbols - this is needed to set 72 length.
        dwt_dw3000_setplenfine(dw, 8);
    }
    else
    {
        // clear the setting in the FINE_PLEN register.
        dwt_dw3000_setplenfine(dw, 0);
    }

    // configure optimal preamble detection threshold.
    dwt_write32bitoffsetreg(dw, DTUNE3_ID, 0, PD_THRESH_OPTIMAL);

    /////////////////////////////////////////////////////////////////////////
    // CHAN_CTRL
    temp = dwt_read32bitoffsetreg(dw, CHAN_CTRL_ID, 0);
    temp &= (~(CHAN_CTRL_RX_PCODE_BIT_MASK | CHAN_CTRL_TX_PCODE_BIT_MASK | CHAN_CTRL_SFD_TYPE_BIT_MASK | CHAN_CTRL_RF_CHAN_BIT_MASK));

    if (chan == 9)
    {
        temp |= CHAN_CTRL_RF_CHAN_BIT_MASK;
    }

    temp |= (CHAN_CTRL_RX_PCODE_BIT_MASK & ((uint32_t)config->rxCode << CHAN_CTRL_RX_PCODE_BIT_OFFSET));
    temp |= (CHAN_CTRL_TX_PCODE_BIT_MASK & ((uint32_t)config->txCode << CHAN_CTRL_TX_PCODE_BIT_OFFSET));
    temp |= (CHAN_CTRL_SFD_TYPE_BIT_MASK & ((uint32_t)config->sfdType << CHAN_CTRL_SFD_TYPE_BIT_OFFSET));

    dwt_write32bitoffsetreg(dw, CHAN_CTRL_ID, 0, temp);

    /////////////////////////////////////////////////////////////////////////
    // TX_FCTRL
    // Set up TX Preamble Size, PRF and Data Rate
    dwt_modify32bitoffsetreg(dw, TX_FCTRL_ID, 0, ~(TX_FCTRL_TXBR_BIT_MASK | TX_FCTRL_TXPSR_BIT_MASK),
        ((uint32_t)config->dataRate << TX_FCTRL_TXBR_BIT_OFFSET) | ((uint32_t)config->txPreambLength) << TX_FCTRL_TXPSR_BIT_OFFSET);

    // DTUNE (SFD timeout)
    // Don't allow 0 - SFD timeout will always be enabled
    if (config->sfdTO == 0)
    {
        config->sfdTO = DWT_SFDTOC_DEF;
    }
    dwt_write16bitoffsetreg(dw, DTUNE0_ID, 2, config->sfdTO);

    if (LOCAL_DATA(dw)->channel != chan)
    {
        // if in IDLE_PLL then need to switch to IDLE_RC prior to re-calibrating the PLL for different channel
        if (dwt_read8bitoffsetreg(dw, SYS_STATE_LO_ID, 2) == 0x3)
        {
            dwt_dw3000_setdwstate(dw, DWT_DW_IDLE_RC);
        }
        ///////////////////////
        // RF
        if (chan == 9)
        {
            // Setup TX analog for ch9
            dwt_write32bitoffsetreg(dw, TX_CTRL_HI_ID, 0, RF_TXCTRL_CH9);
            dwt_write16bitoffsetreg(dw, PLL_CFG_ID, 0, RF_PLL_CFG_CH9);
        }
        else
        {
            // Setup TX analog for ch5
            dwt_write32bitoffsetreg(dw, TX_CTRL_HI_ID, 0, RF_TXCTRL_CH5);
            dwt_write16bitoffsetreg(dw, PLL_CFG_ID, 0, RF_PLL_CFG_CH5);
        }

        dwt_write8bitoffsetreg(dw, LDO_RLOAD_ID, 1, LDO_RLOAD_VAL_B1);
        dwt_write8bitoffsetreg(dw, TX_CTRL_LO_ID, 2, RF_TXCTRL_LO_B2);
        dwt_write8bitoffsetreg(dw, PLL_CAL_ID, 0, RF_PLL_CFG_LD); // Extend the lock delay

        // Verify PLL lock bit is cleared
        dwt_write8bitoffsetreg(dw, SYS_STATUS_ID, 0, SYS_STATUS_CP_LOCK_BIT_MASK);

        ///////////////////////
        // auto cal the PLL and change to IDLE_PLL state
        dwt_dw3000_setdwstate(dw, DWT_DW_IDLE);

        for (flag = 1, cnt = 0; cnt < MAX_RETRIES_FOR_PLL; cnt++)
        {
            deca_usleep(DELAY_20uUSec);
            if (dwt_read8bitoffsetreg(dw, SYS_STATUS_ID, 0) & SYS_STATUS_CP_LOCK_BIT_MASK)
            { // PLL is locked
                flag = 0;
                break;
            }
        }
        if (flag)
        {
            return DWT_ERROR;
        }

        LOCAL_DATA(dw)->channel = chan;
    }

    // only enable DGC for PRF 64
    if ((config->rxCode >= 9) && (config->rxCode <= 24))
    {
        // load RX LUTs
        /* If the OTP has DGC info programmed into it, do a manual kick from OTP. */
        if (LOCAL_DATA(dw)->dgc_otp_set == DWT_DGC_LOAD_FROM_OTP)
        {
            _dwt_kick_dgc_on_wakeup(dw, chan);
        }
        /* Else we manually program hard-coded values into the DGC registers. */
        else
        {
            dwt_dw3000_configmrxlut(dw, chan);
        }
        dwt_modify16bitoffsetreg(dw, DGC_CFG_ID, 0x0, (uint16_t)~DGC_CFG_THR_64_BIT_MASK, DWT_DGC_CFG << DGC_CFG_THR_64_BIT_OFFSET);
    }
    else
    {
        dwt_and8bitoffsetreg(dw, DGC_CFG_ID, 0x0, (uint8_t)~DGC_CFG_RX_TUNE_EN_BIT_MASK);
    }

    ///////////////////////
    // PGF

    // if the RX calibration routine fails the device receiver performance will be severely affected, the application should reset and try again
    error = dwt_dw3000_pgf_cal(dw, 1);
#if DEBUG_PRINT
    if (error != 1)
    {
        printf("\nPGF CAL FAIL!!\n\n");
        printf("Result:%d\n", error);
    }
#endif

    return error;
} // end dwt_configure()

/*! ------------------------------------------------------------------------------------------------------------------
 *
 * @brief This function runs the PGF calibration. This is needed prior to reception.
 * Note: If the RX calibration routine fails the device receiver performance will be severely affected, the application should reset and try again
 *
 * input parameters
 * @param dw       -   DW3xxx chip descriptor handler.
 * @param ldoen    -   if set to 1 the function will enable LDOs prior to calibration and disable afterwards.
 *
 * return result of PGF calibration (DWT_ERROR/-1 = error)
 */
static int dwt_dw3000_pgf_cal(dwchip_t *dw, int ldoen)
{
    int temp;
    uint16_t val;

    // PGF needs LDOs turned on - ensure PGF LDOs are enabled
    if (ldoen == 1)
    {
        val = dwt_read16bitoffsetreg(dw, LDO_CTRL_ID, 0);

        dwt_or16bitoffsetreg(dw, LDO_CTRL_ID, 0, (LDO_CTRL_LDO_VDDIF2_EN_BIT_MASK | LDO_CTRL_LDO_VDDMS3_EN_BIT_MASK | LDO_CTRL_LDO_VDDMS1_EN_BIT_MASK));
    }

    // Run PGF Cal
    temp = dwt_dw3000_run_pgfcal(dw);

    // Turn off RX LDOs if previously off
    if (ldoen == 1)
    {
        dwt_and16bitoffsetreg(dw, LDO_CTRL_ID, 0, val); // restore LDO values
    }
    return temp;
}

/*! ------------------------------------------------------------------------------------------------------------------

 * @brief This function runs the PGF calibration. This is needed prior to reception.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * return result of PGF calibration (DWT_ERROR/-1 = error)

 */
static int dwt_dw3000_run_pgfcal(dwchip_t *dw)
{
    int result = DWT_SUCCESS;
    uint32_t data;
    uint32_t val = 0;
    uint8_t cnt, flag;
    // put into cal mode
    // Turn on delay mode
    data = (((uint32_t)0x02) << RX_CAL_CFG_COMP_DLY_BIT_OFFSET) | (RX_CAL_CFG_CAL_MODE_BIT_MASK & 0x1);
    dwt_write32bitoffsetreg(dw, RX_CAL_CFG_ID, 0x0, data);
    // Trigger PGF Cal
    dwt_or8bitoffsetreg(dw, RX_CAL_CFG_ID, 0x0, RX_CAL_CFG_CAL_EN_BIT_MASK);

    for (flag = 1, cnt = 0; cnt < MAX_RETRIES_FOR_PGF; cnt++)
    {
        deca_usleep(DELAY_20uUSec);
        if (dwt_read8bitoffsetreg(dw, RX_CAL_STS_ID, 0x0) == 1)
        { // PGF cal is complete
            flag = 0;
            break;
        }
    }
    if (flag)
    {
        result = DWT_ERROR;
    }

    // Put into normal mode
    dwt_write8bitoffsetreg(dw, RX_CAL_CFG_ID, 0x0, 0);
    dwt_write8bitoffsetreg(dw, RX_CAL_STS_ID, 0x0, 1); // clear the status
    dwt_or8bitoffsetreg(dw, RX_CAL_CFG_ID, 0x2, 0x1); // enable reading
    val = dwt_read32bitoffsetreg(dw, RX_CAL_RESI_ID, 0x0);
    if (val == ERR_RX_CAL_FAIL)
    {
        // PGF I Cal Fail
        result = DWT_ERROR;
    }
    val = dwt_read32bitoffsetreg(dw, RX_CAL_RESQ_ID, 0x0);
    if (val == ERR_RX_CAL_FAIL)
    {
        // PGF Q Cal Fail
        result = DWT_ERROR;
    }

    return result;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This API function writes the antenna delay (in time units) to RX registers
 *
 * input parameters:
 * @param dw      - DW3xxx chip descriptor handler.
 * @param rxDelay - this is the total (RX) antenna delay value, which
 *                          will be programmed into the RX register
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_setrxantennadelay(dwchip_t *dw, uint16_t rxDelay)
{
    // Set the RX antenna delay for auto TX timestamp adjustment
    dwt_write16bitoffsetreg(dw, CIA_CONF_ID, 0, rxDelay);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This API function writes the antenna delay (in time units) to TX registers
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param txDelay - this is the total (TX) antenna delay value, which
 *                          will be programmed into the TX delay register
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_settxantennadelay(dwchip_t *dw, uint16_t txDelay)
{
    // Set the TX antenna delay for auto TX timestamp adjustment
    dwt_write16bitoffsetreg(dw, TX_ANTD_ID, 0, txDelay);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This API function writes the supplied TX data into the DW3000's
 * TX buffer.  The input parameters are the data length in bytes and a pointer
 * to those data bytes.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param txDataLength   - This is the total length of data (in bytes) to write to the tx buffer.
 *                         Note: the size of tx buffer is 1024 bytes.
 *                         The standard PHR mode allows to transmit frames of up to 127 bytes (including 2 byte CRC)
 *                         The extended PHR mode allows to transmit frames of up to 1023 bytes (including 2 byte CRC)
 *                         if > 127 is programmed, DWT_PHRMODE_EXT needs to be set in the phrMode configuration
 *                         see dwt_configure function
 * @param txDataBytes    - Pointer to the user’s buffer containing the data to send.
 * @param txBufferOffset - This specifies an offset in the DW IC’s TX Buffer at which to start writing data.
 *
 * output parameters
 *
 * returns DWT_SUCCESS for success, or DWT_ERROR for error
 */
static int dwt_dw3000_writetxdata(dwchip_t *dw, uint16_t txDataLength, uint8_t *txDataBytes, uint16_t txBufferOffset)
{
#ifdef DWT_API_ERROR_CHECK
//    assert((LOCAL_DATA(dw)->longFrames && (txDataLength <= EXT_FRAME_LEN)) || (txDataLength <= STD_FRAME_LEN));
//    assert((txBufferOffset + txDataLength) < TX_BUFFER_MAX_LEN);
#endif

    if ((txBufferOffset + txDataLength) < TX_BUFFER_MAX_LEN)
    {
        if (txBufferOffset <= REG_DIRECT_OFFSET_MAX_LEN)
        {
            /* Directly write the data to the IC TX buffer */
            dwt_writetodevice(dw, TX_BUFFER_ID, txBufferOffset, txDataLength, txDataBytes);
        }
        else
        {
            /* Program the indirect offset register A for specified offset to TX buffer */
            dwt_write32bitreg(dw, INDIRECT_ADDR_A_ID, (TX_BUFFER_ID >> 16));
            dwt_write32bitreg(dw, ADDR_OFFSET_A_ID, txBufferOffset);

            /* Indirectly write the data to the IC TX buffer */
            dwt_writetodevice(dw, INDIRECT_POINTER_A_ID, 0, txDataLength, txDataBytes);
        }
        return DWT_SUCCESS;
    }
    else
        return DWT_ERROR;
} // end dwt_writetxdata()

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This API function configures the TX frame control register before the transmission of a frame
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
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
static void dwt_dw3000_writetxfctrl(dwchip_t *dw, uint16_t txFrameLength, uint16_t txBufferOffset, uint8_t ranging)
{
    uint32_t reg32;
#ifdef DWT_API_ERROR_CHECK
//    assert((LOCAL_DATA(dw)->longFrames && (txFrameLength <= EXT_FRAME_LEN)) || (txFrameLength <= STD_FRAME_LEN));
#endif

    // DW3000/3700 - if offset is > 127, 128 needs to be added before data is written, this will be subtracted internally
    // prior to writing the data
    if (txBufferOffset <= 127)
    {
        // Write the frame length to the TX frame control register
        reg32 = txFrameLength | ((uint32_t)(txBufferOffset) << TX_FCTRL_TXB_OFFSET_BIT_OFFSET) | ((uint32_t)ranging << TX_FCTRL_TR_BIT_OFFSET);
        dwt_modify32bitoffsetreg(dw, TX_FCTRL_ID, 0, ~(TX_FCTRL_TXB_OFFSET_BIT_MASK | TX_FCTRL_TR_BIT_MASK | TX_FCTRL_TXFLEN_BIT_MASK), reg32);
    }
    else
    {
        // Write the frame length to the TX frame control register
        reg32 = txFrameLength | ((uint32_t)(txBufferOffset + DWT_TX_BUFF_OFFSET_ADJUST) << TX_FCTRL_TXB_OFFSET_BIT_OFFSET)
                | ((uint32_t)ranging << TX_FCTRL_TR_BIT_OFFSET);
        dwt_modify32bitoffsetreg(dw, TX_FCTRL_ID, 0, ~(TX_FCTRL_TXB_OFFSET_BIT_MASK | TX_FCTRL_TR_BIT_MASK | TX_FCTRL_TXFLEN_BIT_MASK), reg32);
        // DW3000/3700 - need to read this to load the correct TX buffer offset value
        reg32 = dwt_read8bitoffsetreg(dw, SAR_CTRL_ID, 0);
    }

} // end dwt_writetxfctrl()

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This API function is used to configure frame preamble length, the frame premable length can be
 * configured in steps of 8, from 16 to 2048 symbols. If a non-zero value is configured, then the TXPSR_PE setting is ignored.
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param preambleLength - sets the length of the preamble, value of 0 disables this setting and the length of the
 *                         frame will be dependent on the TXPSR_PE setting as configured by dwt_configure function
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_setplenfine(dwchip_t *dw, uint8_t preambleLength)
{
    dwt_write8bitoffsetreg(dw, TX_FCTRL_HI_ID, 1, preambleLength);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the data from the RX scratch buffer, from an offset location given by offset parameter.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param buffer - the buffer into which the data will be read
 * @param length - the length of data to read (in bytes)
 * @param rxBufferOffset - the offset in the rx buffer from which to read the data
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_read_rx_scratch_data(dwchip_t *dw, uint8_t *buffer, uint16_t length, uint16_t rxBufferOffset)
{
    //!!Check later if needs range protection.

    /* Directly read data from the IC to the buffer */
    dwt_readfromdevice(dw, SCRATCH_RAM_ID, rxBufferOffset, length, buffer);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the data from the RX buffer, from an offset location give by offset parameter
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param buffer - the buffer into which the data will be read
 * @param length - the length of data to read (in bytes)
 * @param rxBufferOffset - the offset in the rx buffer from which to read the data
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_readrxdata(dwchip_t *dw, uint8_t *buffer, uint16_t length, uint16_t rxBufferOffset)
{
    uint32_t rx_buff_addr;

    if (LOCAL_DATA(dw)->dblbuffon == DBL_BUFF_ACCESS_BUFFER_1) // if the flag is 0x3 we are reading from RX_BUFFER_1
    {
        rx_buff_addr = RX_BUFFER_1_ID;
    }
    else // reading from RX_BUFFER_0 - also when non-double buffer mode
    {
        rx_buff_addr = RX_BUFFER_0_ID;
    }

    if ((rxBufferOffset + length) <= RX_BUFFER_MAX_LEN)
    {
        if (rxBufferOffset <= REG_DIRECT_OFFSET_MAX_LEN)
        {
            /* Directly read data from the IC to the buffer */
            dwt_readfromdevice(dw, rx_buff_addr, rxBufferOffset, length, buffer);
        }
        else
        {
            /* Program the indirect offset registers B for specified offset to RX buffer */
            dwt_write32bitreg(dw, INDIRECT_ADDR_A_ID, (rx_buff_addr >> 16));
            dwt_write32bitreg(dw, ADDR_OFFSET_A_ID, rxBufferOffset);

            /* Indirectly read data from the IC to the buffer */
            dwt_readfromdevice(dw, INDIRECT_POINTER_A_ID, 0, length, buffer);
        }
    }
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
 * @param dw - DW3xxx chip descriptor handler.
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
static void dwt_dw3000_readaccdata(dwchip_t *dw, uint8_t *buffer, uint16_t length, uint16_t accOffset)
{
    // Force on the ACC clocks if we are sequenced
    dwt_or16bitoffsetreg(dw, CLK_CTRL_ID, 0x0, CLK_CTRL_ACC_MCLK_EN_BIT_MASK | CLK_CTRL_ACC_CLK_EN_BIT_MASK);

    if ((accOffset + length) <= ACC_BUFFER_MAX_LEN)
    {
        if (accOffset <= REG_DIRECT_OFFSET_MAX_LEN)
        {
            /* Directly read data from the IC to the buffer */
            dwt_readfromdevice(dw, ACC_MEM_ID, accOffset, length, buffer);
        }
        else
        {
            /* Program the indirect offset registers B for specified offset to ACC */
            dwt_write32bitreg(dw, INDIRECT_ADDR_A_ID, (ACC_MEM_ID >> 16));
            dwt_write32bitreg(dw, ADDR_OFFSET_A_ID, accOffset);

            /* Indirectly read data from the IC to the buffer */
            dwt_readfromdevice(dw, INDIRECT_POINTER_A_ID, 0, length, buffer);
        }
    }
    else
    {
//        assert(0);
    }

    // Revert clocks back
    dwt_and16bitoffsetreg(dw, CLK_CTRL_ID, 0x0, (uint16_t) ~(CLK_CTRL_ACC_MCLK_EN_BIT_MASK | CLK_CTRL_ACC_CLK_EN_BIT_MASK));
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the crystal offset (relating to the frequency offset of the far DW3000 device compared to this one)
 *        Note: the returned signed 16-bit number should be divided by by 2^26 to get ppm offset.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * return value - the (int12) signed offset value. (s[-15:-26])
 *                A positive value means the local RX clock is running faster than the remote TX device.
 */
static int16_t dwt_dw3000_readclockoffset(dwchip_t *dw)
{
    int16_t regval;

    switch (LOCAL_DATA(dw)->dblbuffon)
    // if the flag is non zero - we are either accessing RX_BUFFER_0 or RX_BUFFER_1
    {
    case DBL_BUFF_ACCESS_BUFFER_1:
        //!!! Assumes that Indirect pointer register B was already set. This is done in the dwt_setdblrxbuffmode when mode is enabled.
        regval = dwt_read16bitoffsetreg(dw, INDIRECT_POINTER_B_ID, (BUF1_CIA_DIAG_0 - BUF1_RX_FINFO));
        break;
    case DBL_BUFF_ACCESS_BUFFER_0:
        regval = dwt_read16bitoffsetreg(dw, BUF0_CIA_DIAG_0, 0);
        break;
    default:
        regval = dwt_read16bitoffsetreg(dw, CIA_DIAG_0_ID, 0);
        break;
    }

    regval &= CIA_DIAG_0_COE_PPM_BIT_MASK;
    // Bit 12 is sign, make the number to be sign extended if this bit is '1'
    regval <<= BIT12_SIGN_SHIFT;
    regval >>= BIT12_SIGN_SHIFT;

    return regval;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the RX carrier integrator value (relating to the frequency offset of the TX node)
 *
 * NOTE: This is a 21-bit signed quantity, the function sign extends the most significant bit, which is bit #20
 *       (numbering from bit zero) to return a 32-bit signed integer value.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * return value - the (int32_t) signed carrier integrator value.
 *                A positive value means the local RX clock is running slower than the remote TX device.
 */
static int32_t dwt_dw3000_readcarrierintegrator(dwchip_t *dw)
{
    uint32_t regval = 0;

    int j;
    uint8_t buffer[DRX_CARRIER_INT_LEN];

    /* Read 3 bytes into buffer (21-bit quantity) */
    dwt_readfromdevice(dw, DRX_DIAG3_ID, 0, DRX_CARRIER_INT_LEN, buffer);

    // arrange the three bytes into an unsigned integer value
    for (j = (DRX_CARRIER_INT_LEN - 1); j >= 0; j--)
    {
        regval = (regval << 8) + buffer[j];
    }

    if (regval & B20_SIGN_EXTEND_TEST)
    {
        regval |= B20_SIGN_EXTEND_MASK; // sign extend bit #20 to whole word
    }

    return (int32_t)regval; // cast unsigned value to signed quantity.
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function reads the STS signal quality index
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param rxStsQualityIndex - the (int16_t) signed STS quality index value.
 *
 * output parameters
 * return value - >=0 for good and < 0 if bad STS quality.
 *
 * Note: For the 64 MHz PRF if value is >= 90% of the STS length then we can assume good STS reception.
 *       Otherwise the STS timestamp may not be accurate.
 */
static int dwt_dw3000_readstsquality(dwchip_t *dw, int16_t *rxStsQualityIndex)
{
    uint16_t preambleCount;

    // read STS preamble count value
    preambleCount = dwt_read16bitoffsetreg(dw, STS_STS_ID, 0) & STS_STS_ACC_QUAL_BIT_MASK;

    if (preambleCount & STS_ACC_CP_QUAL_SIGNTST)
    {
        preambleCount |= STS_ACC_CP_QUAL_SIGNEXT;
    }

    *rxStsQualityIndex = (int16_t)preambleCount;

    // determine if the STS Rx quality is good or bad (return >=0 for good and < 0 if bad)
    return (int)((int16_t)preambleCount - LOCAL_DATA(dw)->ststhreshold);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function reads the STS status
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param stsStatus - the (uint16_t) STS status value. 9 bits of this buffer are populated with various STS statuses. The
 *                    remaining 7 bits are ignored.
 * @param sts_num   - 0 for 1st STS, 1 for 2nd STS (2nd only valid when PDOA Mode 3 is used)
 *
 * output parameters
 * return value DWT_SUCCESS for good/valid STS status, DWT_ERROR if bad STS status.
 */
static int dwt_dw3000_readstsstatus(dwchip_t *dw, uint16_t *stsStatus, int sts_num)
{
    int ret = DWT_SUCCESS;
    uint32_t stsStatusRegAdd = (sts_num == 1) ? BUF0_STS1_STAT : BUF0_STS_STAT;
    uint32_t stsStatusRegAddN = (sts_num == 1) ? STS1_TOA_HI_ID : STS_TOA_HI_ID;

    switch (LOCAL_DATA(dw)->dblbuffon)
    // check if in double buffer mode and if so which buffer host is currently accessing
    {
    case DBL_BUFF_ACCESS_BUFFER_1:
        //!!! Assumes that Indirect pointer register B was already set. This is done in the dwt_setdblrxbuffmode when mode is enabled.
        *stsStatus = dwt_read16bitoffsetreg(dw, INDIRECT_POINTER_B_ID, (stsStatusRegAdd - BUF0_RX_FINFO + 2)) >> 7;
        break;
    case DBL_BUFF_ACCESS_BUFFER_0:
        *stsStatus = (dwt_read16bitoffsetreg(dw, stsStatusRegAdd, 2) >> 7);
        break;
    default:
        *stsStatus = (dwt_read16bitoffsetreg(dw, stsStatusRegAddN, 2) >> 7);
        break;
    }

    // determine if the STS is ok
    if (*stsStatus != 0 /*& DWT_SFD_COUNT_WARN*/)
    {
        ret = DWT_ERROR;
    }

    return ret;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function reads the RX signal quality diagnostic data
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param diagnostics - diagnostic structure pointer, this will contain the diagnostic data read from the DW3000
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_readdiagnostics(dwchip_t *dw, dwt_rxdiag_t *diagnostics)
{
    int i;
    int offset_0xd;
    int offset_buff = BUF0_RX_FINFO;
    // address from 0xC0000 to 0xD0068 (108*2 bytes) - when using normal mode, or 232 length for max logging when in Double Buffer mode
    uint8_t temp[DB_MAX_DIAG_SIZE];
    // minimal diagnostics - 40 bytes

    switch (LOCAL_DATA(dw)->dblbuffon)
    // check if in double buffer mode and if so which buffer host is currently accessing
    {
    case DBL_BUFF_ACCESS_BUFFER_1:
        offset_buff = BUF1_RX_FINFO;
#ifndef WIN32
//        __attribute__((fallthrough));
        /* FALLTHRU */
#endif
    // no break
    case DBL_BUFF_ACCESS_BUFFER_0:

        if (LOCAL_DATA(dw)->dblbuffon == DBL_BUFF_ACCESS_BUFFER_1)
        {
            /* Program the indirect offset registers B for specified offset to swinging set buffer B */
            //!!! Assumes that Indirect pointer register B was already set. This is done in the dwt_setdblrxbuffmode when mode is enabled.
            /* Indirectly read data from the IC to the buffer */
            if (LOCAL_DATA(dw)->cia_diagnostic & DW_CIA_DIAG_LOG_MAX)
            {
                dwt_readfromdevice(dw, INDIRECT_POINTER_B_ID, 0, DB_MAX_DIAG_SIZE, temp);
            }
            else if (LOCAL_DATA(dw)->cia_diagnostic & DW_CIA_DIAG_LOG_MID)
            {
                dwt_readfromdevice(dw, INDIRECT_POINTER_B_ID, 0, DB_MID_DIAG_SIZE, temp);
            }
            else
            {
                dwt_readfromdevice(dw, INDIRECT_POINTER_B_ID, 0, DB_MIN_DIAG_SIZE, temp);
            }
        }
        else
        {
            if (LOCAL_DATA(dw)->cia_diagnostic & DW_CIA_DIAG_LOG_MAX)
            {
                dwt_readfromdevice(dw, offset_buff, 0, DB_MAX_DIAG_SIZE, temp);
            }
            else if (LOCAL_DATA(dw)->cia_diagnostic & DW_CIA_DIAG_LOG_MID)
            {
                dwt_readfromdevice(dw, offset_buff, 0, DB_MID_DIAG_SIZE, temp);
            }
            else
            {
                dwt_readfromdevice(dw, offset_buff, 0, DB_MIN_DIAG_SIZE, temp);
            }
        }

        for (i = 0; i < (CIA_I_RX_TIME_LEN + 1); i++)
        {
            diagnostics->tdoa[i] = temp[i + (BUF0_TDOA - BUF0_RX_FINFO)]; // timestamp difference of the 2 STS RX timestamps
        }

        // Estimated xtal offset of remote device
        diagnostics->xtalOffset = ((int16_t)temp[BUF0_CIA_DIAG_0 - BUF0_RX_FINFO + 1] << 8 | temp[BUF0_CIA_DIAG_0 - BUF0_RX_FINFO]) & 0x1FFF;

        // phase difference of the 2 STS POAs (signed in [1:-11])
        diagnostics->pdoa = ((int16_t)temp[BUF0_PDOA - BUF0_RX_FINFO + 3] << 8 | temp[BUF0_PDOA - BUF0_RX_FINFO + 2]) & 0x3FFF;
        if (diagnostics->pdoa & 0x2000)
        {
            diagnostics->pdoa |= 0xC000; // sign extend
        }

        // Number accumulated symbols [11:0] for Ipatov sequence
        diagnostics->ipatovAccumCount = ((uint16_t)temp[BUF0_IP_DIAG_12 - BUF0_RX_FINFO + 1] << 8 | temp[BUF0_IP_DIAG_12 - BUF0_RX_FINFO]) & 0xFFF;

        if (LOCAL_DATA(dw)->cia_diagnostic & DW_CIA_DIAG_LOG_MIN)
        {
            break;
        }

        for (i = 0; i < CIA_I_RX_TIME_LEN; i++)
        {
            // RX timestamp from Ipatov sequence
            diagnostics->ipatovRxTime[i] = temp[i + BUF0_IP_TS - BUF0_RX_FINFO];
            // RX timestamp from STS
            diagnostics->stsRxTime[i] = temp[i + BUF0_STS_TS - BUF0_RX_FINFO];
            // RX timestamp from STS1
            diagnostics->sts2RxTime[i] = temp[i + BUF0_STS1_TS - BUF0_RX_FINFO];
        }
        // RX status info for Ipatov sequence
        diagnostics->ipatovRxStatus = temp[BUF0_IP_TS - BUF0_RX_FINFO + CIA_C_STAT_OFFSET];
        // Phase of arrival as computed from the Ipatov CIR (signed rad*2-12)
        diagnostics->ipatovPOA = (uint16_t)temp[BUF0_IP_TS - BUF0_RX_FINFO + 2] << 8 | temp[BUF0_IP_TS - BUF0_RX_FINFO + 1];

        // RX status info for STS
        diagnostics->stsRxStatus
            = (((uint16_t)temp[BUF0_STS_STAT - BUF0_RX_FINFO + CIA_C_STAT_OFFSET + 1] << 8) + temp[BUF0_STS_STAT - BUF0_RX_FINFO + CIA_C_STAT_OFFSET]) >> 7;
        // Phase of arrival as computed from the STS 1 CIR (signed rad*2-12)
        diagnostics->stsPOA = (uint16_t)temp[BUF0_STS_TS - BUF0_RX_FINFO + 2] << 8 | temp[BUF0_STS_TS - BUF0_RX_FINFO + 1];

        // RX status info for STS1
        diagnostics->sts2RxStatus
            = (((uint16_t)temp[BUF0_STS1_STAT - BUF0_RX_FINFO + CIA_C_STAT_OFFSET + 1] << 8) + temp[BUF0_STS1_STAT - BUF0_RX_FINFO + CIA_C_STAT_OFFSET]) >> 7;
        // Phase of arrival as computed from the STS 1 CIR (signed rad*2-12)
        diagnostics->sts2POA = (uint16_t)temp[BUF0_STS1_TS - BUF0_RX_FINFO + 2] << 8 | temp[BUF0_STS1_TS - BUF0_RX_FINFO + 1];

        if (LOCAL_DATA(dw)->cia_diagnostic & DW_CIA_DIAG_LOG_MID)
            break;

        // Diagnostics common to both sequences (carrier integrator [28:8] and resampler delay [7:0])
        diagnostics->ciaDiag1 = ((uint32_t)temp[BUF0_CIA_DIAG_1 - BUF0_RX_FINFO + 3] << 24 | (uint32_t)temp[BUF0_CIA_DIAG_1 - BUF0_RX_FINFO + 2] << 16
                                    | (uint32_t)temp[BUF0_CIA_DIAG_1 - BUF0_RX_FINFO + 1] << 8 | (uint32_t)temp[BUF0_CIA_DIAG_1 - BUF0_RX_FINFO])
                                & 0x1FFFFFFF;

        // IP
        // index [30:21] and amplitude [20:0] of peak sample in Ipatov sequence CIR
        diagnostics->ipatovPeak = ((uint32_t)temp[BUF0_IP_DIAG_0 - BUF0_RX_FINFO + 3] << 24 | (uint32_t)temp[BUF0_IP_DIAG_0 - BUF0_RX_FINFO + 2] << 16
                                      | (uint32_t)temp[BUF0_IP_DIAG_0 - BUF0_RX_FINFO + 1] << 8 | (uint32_t)temp[BUF0_IP_DIAG_0 - BUF0_RX_FINFO])
                                  & 0x7FFFFFFF;
        // channel area allows estimation [16:0] of channel power for the Ipatov sequence
        diagnostics->ipatovPower = ((uint32_t)temp[BUF0_IP_DIAG_1 - BUF0_RX_FINFO + 3] << 24 | (uint32_t)temp[BUF0_IP_DIAG_1 - BUF0_RX_FINFO + 2] << 16
                                       | (uint32_t)temp[BUF0_IP_DIAG_1 - BUF0_RX_FINFO + 1] << 8 | (uint32_t)temp[BUF0_IP_DIAG_1 - BUF0_RX_FINFO])
                                   & 0x1FFFF;
        // F1 for Ipatov sequence [21:0]
        diagnostics->ipatovF1 = ((uint32_t)temp[BUF0_IP_DIAG_2 - BUF0_RX_FINFO + 3] << 24 | (uint32_t)temp[BUF0_IP_DIAG_2 - BUF0_RX_FINFO + 2] << 16
                                    | (uint32_t)temp[BUF0_IP_DIAG_2 - BUF0_RX_FINFO + 1] << 8 | (uint32_t)temp[BUF0_IP_DIAG_2 - BUF0_RX_FINFO])
                                & 0x3FFFFF;
        // F2 for Ipatov sequence [21:0]
        diagnostics->ipatovF2 = ((uint32_t)temp[BUF0_IP_DIAG_3 - BUF0_RX_FINFO + 3] << 24 | (uint32_t)temp[BUF0_IP_DIAG_3 - BUF0_RX_FINFO + 2] << 16
                                    | (uint32_t)temp[BUF0_IP_DIAG_3 - BUF0_RX_FINFO + 1] << 8 | (uint32_t)temp[BUF0_IP_DIAG_3 - BUF0_RX_FINFO])
                                & 0x3FFFFF;
        // F3 for Ipatov sequence [21:0]
        diagnostics->ipatovF3 = ((uint32_t)temp[BUF0_IP_DIAG_4 - BUF0_RX_FINFO + 3] << 24 | (uint32_t)temp[BUF0_IP_DIAG_4 - BUF0_RX_FINFO + 2] << 16
                                    | (uint32_t)temp[BUF0_IP_DIAG_4 - BUF0_RX_FINFO + 1] << 8 | (uint32_t)temp[BUF0_IP_DIAG_4 - BUF0_RX_FINFO])
                                & 0x3FFFFF;
        // First path index [15:0] for Ipatov sequence
        diagnostics->ipatovFpIndex = (uint16_t)temp[BUF0_IP_DIAG_8 - BUF0_RX_FINFO + 1] << 8 | temp[BUF0_IP_DIAG_8 - BUF0_RX_FINFO];

        // CP 1
        // index [29:21] and amplitude [20:0] of peak sample in STS CIR
        diagnostics->stsPeak = ((uint32_t)temp[BUF0_STS_DIAG_0 - BUF0_RX_FINFO + 3] << 24 | (uint32_t)temp[BUF0_STS_DIAG_0 - BUF0_RX_FINFO + 2] << 16
                                   | (uint32_t)temp[BUF0_STS_DIAG_0 - BUF0_RX_FINFO + 1] << 8 | (uint32_t)temp[BUF0_STS_DIAG_0 - BUF0_RX_FINFO])
                               & 0x3FFFFFFF;
        // channel area allows estimation of channel power for the STS
        diagnostics->stsPower = ((uint16_t)temp[BUF0_STS_DIAG_1 - BUF0_RX_FINFO + 1] << 8 | temp[BUF0_STS_DIAG_1 - BUF0_RX_FINFO]);
        // F1 for STS [21:0]
        diagnostics->stsF1 = ((uint32_t)temp[BUF0_STS_DIAG_2 - BUF0_RX_FINFO + 3] << 24 | (uint32_t)temp[BUF0_STS_DIAG_2 - BUF0_RX_FINFO + 2] << 16
                                 | (uint32_t)temp[BUF0_STS_DIAG_2 - BUF0_RX_FINFO + 1] << 8 | (uint32_t)temp[BUF0_STS_DIAG_2 - BUF0_RX_FINFO])
                             & 0x3FFFFF;
        // F2 for STS [21:0]
        diagnostics->stsF2 = ((uint32_t)temp[BUF0_STS_DIAG_3 - BUF0_RX_FINFO + 3] << 24 | (uint32_t)temp[BUF0_STS_DIAG_3 - BUF0_RX_FINFO + 2] << 16
                                 | (uint32_t)temp[BUF0_STS_DIAG_3 - BUF0_RX_FINFO + 1] << 8 | (uint32_t)temp[BUF0_STS_DIAG_3 - BUF0_RX_FINFO])
                             & 0x3FFFFF;
        // F3 for STS [21:0]
        diagnostics->stsF3 = ((uint32_t)temp[BUF0_STS_DIAG_4 - BUF0_RX_FINFO + 3] << 24 | (uint32_t)temp[BUF0_STS_DIAG_4 - BUF0_RX_FINFO + 2] << 16
                                 | (uint32_t)temp[BUF0_STS_DIAG_4 - BUF0_RX_FINFO + 1] << 8 | (uint32_t)temp[BUF0_STS_DIAG_4 - BUF0_RX_FINFO])
                             & 0x3FFFFF;
        // First path index [14:0] for STS
        diagnostics->stsFpIndex = ((uint16_t)temp[BUF0_STS_DIAG_8 - BUF0_RX_FINFO + 1] << 8 | temp[BUF0_STS_DIAG_8 - BUF0_RX_FINFO]) & 0x7FFF;
        // Number accumulated symbols [11:0] for STS
        diagnostics->stsAccumCount = ((uint16_t)temp[BUF0_STS_DIAG_12 - BUF0_RX_FINFO + 1] << 8 | temp[BUF0_STS_DIAG_12 - BUF0_RX_FINFO]) & 0xFFF;

        // CP 2
        diagnostics->sts2Peak = ((uint32_t)temp[BUF0_STS1_DIAG_0 - BUF0_RX_FINFO + 3] << 24 | (uint32_t)temp[BUF0_STS1_DIAG_0 - BUF0_RX_FINFO + 2] << 16
                                    | (uint32_t)temp[BUF0_STS1_DIAG_0 - BUF0_RX_FINFO + 1] << 8 | (uint32_t)temp[BUF0_STS1_DIAG_0 - BUF0_RX_FINFO])
                                & 0x3FFFFFFF; // index [29:21] and amplitude [20:0] of peak sample in STS CIR
        diagnostics->sts2Power = ((uint16_t)temp[BUF0_STS1_DIAG_1 - BUF0_RX_FINFO + 1] << 8
                                  | temp[BUF0_STS1_DIAG_1 - BUF0_RX_FINFO]); // channel area allows estimation of channel power for the STS
        diagnostics->sts2F1 = ((uint32_t)temp[BUF0_STS1_DIAG_2 - BUF0_RX_FINFO + 3] << 24 | (uint32_t)temp[BUF0_STS1_DIAG_2 - BUF0_RX_FINFO + 2] << 16
                                  | (uint32_t)temp[BUF0_STS1_DIAG_2 - BUF0_RX_FINFO + 1] << 8 | (uint32_t)temp[BUF0_STS1_DIAG_2 - BUF0_RX_FINFO])
                              & 0x3FFFFF; // F1 for STS [21:0]
        diagnostics->sts2F2 = ((uint32_t)temp[BUF0_STS1_DIAG_3 - BUF0_RX_FINFO + 3] << 24 | (uint32_t)temp[BUF0_STS1_DIAG_3 - BUF0_RX_FINFO + 2] << 16
                                  | (uint32_t)temp[BUF0_STS1_DIAG_3 - BUF0_RX_FINFO + 1] << 8 | (uint32_t)temp[BUF0_STS1_DIAG_3 - BUF0_RX_FINFO])
                              & 0x3FFFFF; // F2 for STS [21:0]
        diagnostics->sts2F3 = ((uint32_t)temp[BUF0_STS1_DIAG_4 - BUF0_RX_FINFO + 3] << 24 | (uint32_t)temp[BUF0_STS1_DIAG_4 - BUF0_RX_FINFO + 2] << 16
                                  | (uint32_t)temp[BUF0_STS1_DIAG_4 - BUF0_RX_FINFO + 1] << 8 | (uint32_t)temp[BUF0_STS1_DIAG_4 - BUF0_RX_FINFO])
                              & 0x3FFFFF; // F3 for STS [21:0]
        // First path index [14:0] for STS
        diagnostics->sts2FpIndex = ((uint16_t)temp[BUF0_STS1_DIAG_8 - BUF0_RX_FINFO + 1] << 8 | temp[BUF0_STS1_DIAG_8 - BUF0_RX_FINFO]) & 0x7FFF;
        // Number accumulated symbols [11:0] for STS
        diagnostics->sts2AccumCount = ((uint16_t)temp[BUF0_STS1_DIAG_12 - BUF0_RX_FINFO + 1] << 8 | temp[BUF0_STS1_DIAG_12 - BUF0_RX_FINFO]) & 0xFFF;

        break;

    default: // double buffer is off

        if (1)//LOCAL_DATA(dw)->cia_diagnostic & DW_CIA_DIAG_LOG_ALL)
        {
            dwt_readfromdevice(dw, IP_DIAG_1_ID, 0, 4, temp + 44); // read form 0xC0000 space  (108 bytes)
//            dwt_readfromdevice(dw, STS_DIAG_4_ID, 0, 108, &temp[108]); // read from 0xD0000 space  (108 bytes)
        }
        else // even if other CIA_DIAG logging levels are set (e.g. MAX, MID or MIN) as double buffer is not used, we only log as if only MIN is set
        {
            dwt_readfromdevice(dw, IP_TOA_LO_ID, 0, 40, temp);
        }
/*
        for (i = 0; i < CIA_I_RX_TIME_LEN; i++)
        {
            diagnostics->ipatovRxTime[i] = temp[i]; // RX timestamp from Ipatov sequence
            diagnostics->stsRxTime[i] = temp[i + STS_TOA_LO_ID - IP_TOA_LO_ID]; // RX timestamp from STS
            diagnostics->sts2RxTime[i] = temp[i + STS1_TOA_LO_ID - IP_TOA_LO_ID]; // RX timestamp from STS1
            diagnostics->tdoa[i] = temp[i + CIA_TDOA_0_ID - IP_TOA_LO_ID]; // timestamp difference of the 2 STS RX timestamps
        }
        diagnostics->tdoa[5] = temp[5 + CIA_TDOA_0_ID - IP_TOA_LO_ID];

        // RX status info for Ipatov sequence
        diagnostics->ipatovRxStatus = temp[IP_TOA_HI_ID - IP_TOA_LO_ID + CIA_I_STAT_OFFSET];
        // Phase of arrival as computed from the Ipatov CIR (signed rad*2-12)
        diagnostics->ipatovPOA = (uint16_t)temp[IP_TOA_HI_ID - IP_TOA_LO_ID + 2] << 8 | temp[IP_TOA_HI_ID - IP_TOA_LO_ID + 1];

        // RX status info for STS
        diagnostics->stsRxStatus
            = (((uint16_t)temp[STS_TOA_HI_ID - IP_TOA_LO_ID + CIA_C_STAT_OFFSET + 1] << 8) | temp[STS_TOA_HI_ID - IP_TOA_LO_ID + CIA_C_STAT_OFFSET]) >> 7;
        // Phase of arrival as computed from the STS 1 CIR (signed rad*2-12)
        diagnostics->stsPOA = (uint16_t)temp[STS_TOA_HI_ID - IP_TOA_LO_ID + 2] << 8 | temp[STS_TOA_HI_ID - IP_TOA_LO_ID + 1];

        // RX status info for STS
        diagnostics->sts2RxStatus
            = (((uint16_t)temp[STS1_TOA_HI_ID - IP_TOA_LO_ID + CIA_C_STAT_OFFSET + 1] << 8) | temp[STS_TOA_HI_ID - IP_TOA_LO_ID + CIA_C_STAT_OFFSET]) >> 7;
        // Phase of arrival as computed from the STS 1 CIR (signed rad*2-12)
        diagnostics->sts2POA = (uint16_t)temp[STS1_TOA_HI_ID - IP_TOA_LO_ID + 2] << 8 | temp[STS1_TOA_HI_ID - IP_TOA_LO_ID + 1];

        // phase difference of the 2 STS POAs (signed in [1:-11])
        diagnostics->pdoa = ((int16_t)temp[CIA_TDOA_1_PDOA_ID - IP_TOA_LO_ID + 3] << 8 | temp[CIA_TDOA_1_PDOA_ID - IP_TOA_LO_ID + 2]) & 0x3FFF;
        if (diagnostics->pdoa & 0x2000)
        {
            diagnostics->pdoa |= 0xC000; // sign extend
        }

        // Estimated xtal offset of remote device
        diagnostics->xtalOffset = ((int16_t)temp[CIA_DIAG_0_ID - IP_TOA_LO_ID + 1] << 8 | temp[CIA_DIAG_0_ID - IP_TOA_LO_ID]) & 0x1FFF;

        // Diagnostics common to both sequences
        diagnostics->ciaDiag1 = ((uint32_t)temp[CIA_DIAG_1_ID - IP_TOA_LO_ID + 3] << 24 | (uint32_t)temp[CIA_DIAG_1_ID - IP_TOA_LO_ID + 2] << 16
                                    | (uint32_t)temp[CIA_DIAG_1_ID - IP_TOA_LO_ID + 1] << 8 | (uint32_t)temp[CIA_DIAG_1_ID - IP_TOA_LO_ID])
                                & 0x1FFFFFFF;

//        if ((LOCAL_DATA(dw)->cia_diagnostic & DW_CIA_DIAG_LOG_ALL) == 0)
//        {
//            break; // break here is only logging minimal diagnostics
//        }

        // IP
        diagnostics->ipatovPeak = ((uint32_t)temp[IP_DIAG_0_ID - IP_TOA_LO_ID + 3] << 24 | (uint32_t)temp[IP_DIAG_0_ID - IP_TOA_LO_ID + 2] << 16
                                      | (uint32_t)temp[IP_DIAG_0_ID - IP_TOA_LO_ID + 1] << 8 | (uint32_t)temp[IP_DIAG_0_ID - IP_TOA_LO_ID])
                                  & 0x7FFFFFFF; // index [30:21] and amplitude [20:0] of peak sample in Ipatov sequence CIR
*/
        diagnostics->ipatovPower = ((uint32_t)temp[IP_DIAG_1_ID - IP_TOA_LO_ID + 3] << 24 | (uint32_t)temp[IP_DIAG_1_ID - IP_TOA_LO_ID + 2] << 16
                                       | (uint32_t)temp[IP_DIAG_1_ID - IP_TOA_LO_ID + 1] << 8 | (uint32_t)temp[IP_DIAG_1_ID - IP_TOA_LO_ID])
                                   & 0x1FFFF; // channel area allows estimation [16:0] of channel power for the Ipatov sequence
/*        diagnostics->ipatovF1 = ((uint32_t)temp[IP_DIAG_2_ID - IP_TOA_LO_ID + 3] << 24 | (uint32_t)temp[IP_DIAG_2_ID - IP_TOA_LO_ID + 2] << 16
                                    | (uint32_t)temp[IP_DIAG_2_ID - IP_TOA_LO_ID + 1] << 8 | (uint32_t)temp[IP_DIAG_2_ID - IP_TOA_LO_ID])
                                & 0x3FFFFF; // F1 for Ipatov sequence [21:0]
        diagnostics->ipatovF2 = ((uint32_t)temp[IP_DIAG_3_ID - IP_TOA_LO_ID + 3] << 24 | (uint32_t)temp[IP_DIAG_3_ID - IP_TOA_LO_ID + 2] << 16
                                    | (uint32_t)temp[IP_DIAG_3_ID - IP_TOA_LO_ID + 1] << 8 | (uint32_t)temp[IP_DIAG_3_ID - IP_TOA_LO_ID])
                                & 0x3FFFFF; // F2 for Ipatov sequence [21:0]
        diagnostics->ipatovF3 = ((uint32_t)temp[IP_DIAG_4_ID - IP_TOA_LO_ID + 3] << 24 | (uint32_t)temp[IP_DIAG_4_ID - IP_TOA_LO_ID + 2] << 16
                                    | (uint32_t)temp[IP_DIAG_4_ID - IP_TOA_LO_ID + 1] << 8 | (uint32_t)temp[IP_DIAG_4_ID - IP_TOA_LO_ID])
                                & 0x3FFFFF; // F3 for Ipatov sequence [21:0]
        // First path index [15:0] for Ipatov sequence
        diagnostics->ipatovFpIndex = (uint16_t)temp[IP_DIAG_8_ID - IP_TOA_LO_ID + 1] << 8 | temp[IP_DIAG_8_ID - IP_TOA_LO_ID];
        // Number accumulated symbols [11:0] for Ipatov sequence
        diagnostics->ipatovAccumCount = ((uint16_t)temp[IP_DIAG_12_ID - IP_TOA_LO_ID + 1] << 8 | temp[IP_DIAG_12_ID - IP_TOA_LO_ID]) & 0xFFF;
        if ((LOCAL_DATA(dw)->cia_diagnostic & DW_CIA_DIAG_LOG_ALL) == 0)
        {
            break; // break here is only logging minimal diagnostics
        }

        // STS 1
        diagnostics->stsPeak = ((uint32_t)temp[STS_DIAG_0_ID - IP_TOA_LO_ID + 3] << 24 | (uint32_t)temp[STS_DIAG_0_ID - IP_TOA_LO_ID + 2] << 16
                                   | (uint32_t)temp[STS_DIAG_0_ID - IP_TOA_LO_ID + 1] << 8 | (uint32_t)temp[STS_DIAG_0_ID - IP_TOA_LO_ID])
                               & 0x3FFFFFFF; // index [29:21] and amplitude [20:0] of peak sample in STS CIR
        diagnostics->stsPower = ((uint16_t)temp[STS_DIAG_1_ID - IP_TOA_LO_ID + 1] << 8
                                 | temp[STS_DIAG_1_ID - IP_TOA_LO_ID]); // channel area allows estimation of channel power for the STS
        diagnostics->stsF1 = ((uint32_t)temp[STS_DIAG_2_ID - IP_TOA_LO_ID + 3] << 24 | (uint32_t)temp[STS_DIAG_2_ID - IP_TOA_LO_ID + 2] << 16
                                 | (uint32_t)temp[STS_DIAG_2_ID - IP_TOA_LO_ID + 1] << 8 | (uint32_t)temp[STS_DIAG_2_ID - IP_TOA_LO_ID])
                             & 0x3FFFFF; // F1 for STS [21:0]
        diagnostics->stsF2 = ((uint32_t)temp[STS_DIAG_3_ID - IP_TOA_LO_ID + 3] << 24 | (uint32_t)temp[STS_DIAG_3_ID - IP_TOA_LO_ID + 2] << 16
                                 | (uint32_t)temp[STS_DIAG_3_ID - IP_TOA_LO_ID + 1] << 8 | (uint32_t)temp[STS_DIAG_3_ID - IP_TOA_LO_ID])
                             & 0x3FFFFF; // F2 for STS [21:0]

        offset_0xd = 0x6c; // there are 0x6C bytes in 0xC0000 base before we enter 0xD0000

        diagnostics->stsF3
            = ((uint32_t)temp[STS_DIAG_4_ID - STS_DIAG_4_ID + offset_0xd + 3] << 24 | (uint32_t)temp[STS_DIAG_4_ID - STS_DIAG_4_ID + offset_0xd + 2] << 16
                  | (uint32_t)temp[STS_DIAG_4_ID - STS_DIAG_4_ID + offset_0xd + 1] << 8 | (uint32_t)temp[STS_DIAG_4_ID - STS_DIAG_4_ID + offset_0xd])
              & 0x3FFFFF; // F3 for STS [21:0]
        diagnostics->stsFpIndex = ((uint16_t)temp[STS_DIAG_8_ID - STS_DIAG_4_ID + offset_0xd + 1] << 8 | temp[STS_DIAG_8_ID - STS_DIAG_4_ID + offset_0xd])
                                  & 0x7FFF; // First path index [14:0] for STS
        diagnostics->stsAccumCount = ((uint16_t)temp[STS_DIAG_12_ID - STS_DIAG_4_ID + offset_0xd + 1] << 8 | temp[STS_DIAG_12_ID - STS_DIAG_4_ID + offset_0xd])
                                     & 0xFFF; // Number accumulated symbols [11:0] for STS

        // STS 2
        diagnostics->sts2Peak
            = ((uint32_t)temp[STS1_DIAG_0_ID - STS_DIAG_4_ID + offset_0xd + 3] << 24 | (uint32_t)temp[STS1_DIAG_0_ID - STS_DIAG_4_ID + offset_0xd + 2] << 16
                  | (uint32_t)temp[STS1_DIAG_0_ID - STS_DIAG_4_ID + offset_0xd + 1] << 8 | (uint32_t)temp[STS1_DIAG_0_ID - STS_DIAG_4_ID + offset_0xd])
              & 0x3FFFFFFF; // index [29:21] and amplitude [20:0] of peak sample in STS CIR
        // channel area allows estimation of channel power for the STS
        diagnostics->sts2Power = ((uint16_t)temp[STS1_DIAG_1_ID - STS_DIAG_4_ID + offset_0xd + 1] << 8 | temp[STS1_DIAG_1_ID - STS_DIAG_4_ID + offset_0xd]);
        diagnostics->sts2F1
            = ((uint32_t)temp[STS1_DIAG_2_ID - STS_DIAG_4_ID + offset_0xd + 3] << 24 | (uint32_t)temp[STS1_DIAG_2_ID - STS_DIAG_4_ID + offset_0xd + 2] << 16
                  | (uint32_t)temp[STS1_DIAG_2_ID - STS_DIAG_4_ID + offset_0xd + 1] << 8 | (uint32_t)temp[STS1_DIAG_2_ID - STS_DIAG_4_ID + offset_0xd])
              & 0x3FFFFF; // F1 for STS [21:0]
        diagnostics->sts2F2
            = ((uint32_t)temp[STS1_DIAG_3_ID - STS_DIAG_4_ID + offset_0xd + 3] << 24 | (uint32_t)temp[STS1_DIAG_3_ID - STS_DIAG_4_ID + offset_0xd + 2] << 16
                  | (uint32_t)temp[STS1_DIAG_3_ID - STS_DIAG_4_ID + offset_0xd + 1] << 8 | (uint32_t)temp[STS1_DIAG_3_ID - STS_DIAG_4_ID + offset_0xd])
              & 0x3FFFFF; // F2 for STS [21:0]
        diagnostics->sts2F3
            = ((uint32_t)temp[STS1_DIAG_4_ID - STS_DIAG_4_ID + offset_0xd + 3] << 24 | (uint32_t)temp[STS1_DIAG_4_ID - STS_DIAG_4_ID + offset_0xd + 2] << 16
                  | (uint32_t)temp[STS1_DIAG_4_ID - STS_DIAG_4_ID + offset_0xd + 1] << 8 | (uint32_t)temp[STS1_DIAG_4_ID - STS_DIAG_4_ID + offset_0xd])
              & 0x3FFFFF; // F3 for STS [21:0]
        // First path index [14:0] for STS
        diagnostics->sts2FpIndex
            = ((uint16_t)temp[STS1_DIAG_8_ID - STS_DIAG_4_ID + offset_0xd + 1] << 8 | temp[STS1_DIAG_8_ID - STS_DIAG_4_ID + offset_0xd]) & 0x7FFF;
        // Number accumulated symbols [11:0] for STS
        diagnostics->sts2AccumCount
            = ((uint16_t)temp[STS1_DIAG_12_ID - STS_DIAG_4_ID + offset_0xd + 1] << 8 | temp[STS1_DIAG_12_ID - STS_DIAG_4_ID + offset_0xd]) & 0xFFF;
        break;
*/
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the DGC_DECISION index when RX_TUNING is enabled, this value is used to adjust the
 *        RX level and FP level estimation
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters - the index value to be used in RX level and FP level formulas
 *
 * no return value
 */
static uint8_t dwt_dw3000_get_dgcdecision(dwchip_t *dw)
{
    return ((dwt_read8bitoffsetreg(dw, DGC_DBG_ID, 3) & 0x70) >> 4);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the TX timestamp (adjusted with the programmed antenna delay)
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param timestamp - a pointer to a 5-byte buffer which will store the read TX timestamp time
 *
 * output parameters - the timestamp buffer will contain the value after the function call
 *
 * no return value
 */
static void dwt_dw3000_readtxtimestamp(dwchip_t *dw, uint8_t *timestamp)
{
    dwt_readfromdevice(dw, TX_TIME_LO_ID, 0, TX_TIME_TX_STAMP_LEN, timestamp); // Read bytes directly into buffer
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the high 32-bits of the TX timestamp (adjusted with the programmed antenna delay)
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * returns high 32-bits of TX timestamp
 */
static uint32_t dwt_dw3000_readtxtimestamphi32(dwchip_t *dw)
{
    return dwt_read32bitoffsetreg(dw, TX_TIME_LO_ID, 1); // Offset is 1 to get the 4 upper bytes out of 5
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the low 32-bits of the TX timestamp (adjusted with the programmed antenna delay)
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * returns low 32-bits of TX timestamp
 */
static uint32_t dwt_dw3000_readtxtimestamplo32(dwchip_t *dw)
{
    return dwt_read32bitreg(dw, TX_TIME_LO_ID); // Read TX TIME as a 32-bit register to get the 4 lower bytes out of 5
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the PDOA result, it is the phase difference between either the Ipatov and STS POA (in PDOA mode 1),
 *  or the two STS POAs (in PDOA mode 3), depending on the PDOA mode of operation. (POA - Phase Of Arrival)
 *
 * NOTE: To convert to degrees: float pdoa_deg = ((float)pdoa / (1 << 11)) * 180 / M_PI
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters - the PDOA result (signed in [1:-11] radian units)
 *
 * no return value
 */
static int16_t dwt_dw3000_readpdoa(dwchip_t *dw)
{
    int16_t pdoa;

    switch (LOCAL_DATA(dw)->dblbuffon)
    // check if in double buffer mode and if so which buffer host is currently accessing
    {
    case DBL_BUFF_ACCESS_BUFFER_1:
        //!!! Assumes that Indirect pointer register B was already set. This is done in the dwt_setdblrxbuffmode when mode is enabled.
        pdoa = dwt_read16bitoffsetreg(dw, INDIRECT_POINTER_B_ID, BUF1_PDOA - BUF1_RX_FINFO + 2) & (CIA_TDOA_1_PDOA_PDOA_BIT_MASK >> 16);
        break;
    case DBL_BUFF_ACCESS_BUFFER_0:
        pdoa = dwt_read16bitoffsetreg(dw, BUF0_PDOA, 2) & (CIA_TDOA_1_PDOA_PDOA_BIT_MASK >> 16);
        break;
    default:
        pdoa = dwt_read16bitoffsetreg(dw, CIA_TDOA_1_PDOA_ID, 2) & (CIA_TDOA_1_PDOA_PDOA_BIT_MASK >> 16); // phase difference of the 2 POAs
        break;
    }

    if (pdoa & B12_SIGN_EXTEND_TEST)
    {
        pdoa |= B12_SIGN_EXTEND_MASK; // sign extend
    }

    return pdoa;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function is used to read the TDOA (Time Difference On Arrival). The TDOA value that is read from the
 * register is 41-bits in length. However, 6 bytes (or 48 bits) are read from the register. The remaining 7 bits at
 * the 'top' of the 6 bytes that are not part of the TDOA value should be set to zero and should not interfere with
 * rest of the 41-bit value. However, there is no harm in masking the returned value.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 * @param tdoa: time difference on arrival - buffer of 6 bytes that will be filled with TDOA value by calling this function
 *
 * no return value
 */
static void dwt_dw3000_readtdoa(dwchip_t *dw, uint8_t *tdoa)
{
    // timestamp difference of the 2 cipher RX timestamps
    dwt_readfromdevice(dw, CIA_TDOA_0_ID, 0, CIA_TDOA_LEN, tdoa);
    tdoa[5] &= 0x01; // TDOA value is 41 bits long. You will need to read 6 bytes and mask the highest byte with 0x01
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the RX timestamp (adjusted time of arrival)
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param timestamp - a pointer to a 5-byte buffer which will store the read RX timestamp time
 *
 * output parameters - the timestamp buffer will contain the value after the function call
 *
 * no return value
 */
static void dwt_dw3000_readrxtimestamp(dwchip_t *dw, uint8_t *timestamp)
{
    switch (LOCAL_DATA(dw)->dblbuffon)
    // check if in double buffer mode and if so which buffer host is currently accessing
    {
    case DBL_BUFF_ACCESS_BUFFER_1:
        //!!! Assumes that Indirect pointer register B was already set. This is done in the dwt_setdblrxbuffmode when mode is enabled.
        dwt_readfromdevice(dw, INDIRECT_POINTER_B_ID, BUF1_IP_TS - BUF1_RX_FINFO, RX_TIME_RX_STAMP_LEN, timestamp);
        break;
    case DBL_BUFF_ACCESS_BUFFER_0:
        dwt_readfromdevice(dw, BUF0_IP_TS, 0, RX_TIME_RX_STAMP_LEN, timestamp);
        break;
    default:
        dwt_readfromdevice(dw, IP_TOA_LO_ID, 0, RX_TIME_RX_STAMP_LEN, timestamp); // Get the adjusted time of arrival
        break;
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the raw RX timestamp (RMARKER time) before any CIA first path analysis adjustments
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param timestamp - a pointer to a 4-byte buffer which will store the read RX timestamp time
 *
 * output parameters - the timestamp buffer will contain the value after the function call
 *
 * no return value
 */
static void dwt_dw3000_readrxtimestampunadj(dwchip_t *dw, uint8_t *timestamp)
{
    timestamp[0] = 0;
    dwt_readfromdevice(dw, RX_TIME_RAW_ID, 0, RX_TIME_RX_STAMP_LEN - 1, &timestamp[1]);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the RX timestamp (adjusted time of arrival) w.r.t. Ipatov CIR
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param timestamp - a pointer to a 5-byte buffer which will store the read RX timestamp time
 *
 * output parameters - the timestamp buffer will contain the value after the function call
 *
 * no return value
 */
static void dwt_dw3000_readrxtimestamp_ipatov(dwchip_t *dw, uint8_t *timestamp)
{
    switch (LOCAL_DATA(dw)->dblbuffon)
    // check if in double buffer mode and if so which buffer host is currently accessing
    {
    case DBL_BUFF_ACCESS_BUFFER_1:
        //!!! Assumes that Indirect pointer register B was already set. This is done in the dwt_setdblrxbuffmode when mode is enabled.
        dwt_readfromdevice(dw, INDIRECT_POINTER_B_ID, BUF1_IP_TS - BUF1_RX_FINFO, CIA_I_RX_TIME_LEN, timestamp);
        break;
    case DBL_BUFF_ACCESS_BUFFER_0:
        dwt_readfromdevice(dw, BUF0_IP_TS, 0, CIA_I_RX_TIME_LEN, timestamp);
        break;
    default:
        dwt_readfromdevice(dw, IP_TOA_LO_ID, 0, CIA_I_RX_TIME_LEN, timestamp); // Get the adjusted time of arrival w.r.t. Ipatov CIR
        break;
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the RX timestamp (adjusted time of arrival) w.r.t. STS CIR
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param timestamp - a pointer to a 5-byte buffer which will store the read RX timestamp time
 *
 * output parameters - the timestamp buffer will contain the value after the function call
 *
 * no return value
 */
static void dwt_dw3000_readrxtimestamp_sts(dwchip_t *dw, uint8_t *timestamp)
{
    switch (LOCAL_DATA(dw)->dblbuffon)
    // check if in double buffer mode and if so which buffer host is currently accessing
    {
    case DBL_BUFF_ACCESS_BUFFER_1:
        //!!! Assumes that Indirect pointer register B was already set. This is done in the dwt_setdblrxbuffmode when mode is enabled.
        dwt_readfromdevice(dw, INDIRECT_POINTER_B_ID, BUF1_STS_TS - BUF1_RX_FINFO, CIA_C_RX_TIME_LEN, timestamp);
        break;
    case DBL_BUFF_ACCESS_BUFFER_0:
        dwt_readfromdevice(dw, BUF0_STS_TS, 0, CIA_C_RX_TIME_LEN, timestamp);
        break;
    default:
        dwt_readfromdevice(dw, STS_TOA_LO_ID, 0, CIA_C_RX_TIME_LEN, timestamp); // Get the adjusted time of arrival w.r.t. STS CIR
        break;
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the high 32-bits of the RX timestamp (adjusted with the programmed antenna delay)
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * returns high 32-bits of RX timestamp
 */
static uint32_t dwt_dw3000_readrxtimestamphi32(dwchip_t *dw)
{
    return dwt_read32bitoffsetreg(dw, RX_TIME_0_ID, 1); // Offset is 1 to get the 4 upper bytes out of 5 byte tiemstamp
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the low 32-bits of the RX timestamp (adjusted with the programmed antenna delay)
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * returns low 32-bits of RX timestamp
 */
static uint32_t dwt_dw3000_readrxtimestamplo32(dwchip_t *dw)
{
    return dwt_read32bitreg(dw, RX_TIME_0_ID); // Read RX TIME as a 32-bit register to get the 4 lower bytes out of 5 byte timestamp
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the high 32-bits of the system time
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * returns high 32-bits of system time timestamp
 */
static uint32_t dwt_dw3000_readsystimehi32(dwchip_t *dw)
{
    return dwt_read32bitreg(dw, SYS_TIME_ID);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the system time
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param timestamp - a pointer to a 4-byte buffer which will store the read system time
 *
 * output parameters
 * @param timestamp - the timestamp buffer will contain the value after the function call
 *
 * no return value
 */
static void dwt_dw3000_readsystime(dwchip_t *dw, uint8_t *timestamp)
{
    dwt_readfromdevice(dw, SYS_TIME_ID, 0, SYS_TIME_LEN, timestamp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to enable the frame filtering - (the default option is to
 * accept any data and ACK frames with correct destination address)
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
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
 *       DWT_FF_LE0_PEND             0x400           // Data pending for device at LE0 address. see dwt_configure_le_address for more info
 *       DWT_FF_LE1_PEND             0x800           // Data pending for device at LE1 address. see dwt_configure_le_address for more info
 *       DWT_FF_LE2_PEND             0x1000           // Data pending for device at LE2 address. see dwt_configure_le_address for more info
 *       DWT_FF_LE3_PEND             0x2000          // Data pending for device at LE3 address. see dwt_configure_le_address for more info
 *       DWT_SSADRAPE                0x4000          //Short Source Address Data Request ACK with PEND Enable
 *       DWT_LSADRAPE                0x8000          //Long Source Address Data Request ACK with PEND Enable
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_configureframefilter(dwchip_t *dw, uint16_t enabletype, uint16_t filtermode)
{
    if (enabletype == DWT_FF_ENABLE_802_15_4)
    {
        dwt_or8bitoffsetreg(dw, SYS_CFG_ID, 0, (uint8_t)(SYS_CFG_FFEN_BIT_MASK));
        dwt_write16bitoffsetreg(dw, ADR_FILT_CFG_ID, 0, filtermode);
    }
    else
    {
        // Disable frame filter
        dwt_and8bitoffsetreg(dw, SYS_CFG_ID, 0, (uint8_t)(~(SYS_CFG_FFEN_BIT_MASK)));
        // Clear the configuration
        dwt_write16bitoffsetreg(dw, ADR_FILT_CFG_ID, 0, 0x0);
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to set the PAN ID
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param panID - this is the PAN ID
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_setpanid(dwchip_t *dw, uint16_t panID)
{
    // PAN ID is high 16 bits of register
    dwt_write16bitoffsetreg(dw, PANADR_ID, PANADR_PAN_ID_BYTE_OFFSET, panID);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to set 16-bit (short) address
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param shortAddress - this sets the 16 bit short address
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_setaddress16(dwchip_t *dw, uint16_t shortAddress)
{
    // Short address into low 16 bits
    dwt_write16bitoffsetreg(dw, PANADR_ID, PANADR_SHORTADDR_BIT_OFFSET, shortAddress);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to set the EUI 64-bit (long) address
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param eui64 - this is the pointer to a buffer that contains the 64bit address
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_seteui(dwchip_t *dw, uint8_t *eui64)
{
    dwt_writetodevice(dw, EUI_64_LO_ID, 0, 0x8, eui64);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to get the EUI 64-bit from the DW3000
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param eui64 - this is the pointer to a buffer that will contain the read 64-bit EUI value
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_geteui(dwchip_t *dw, uint8_t *eui64)
{
    dwt_readfromdevice(dw, EUI_64_LO_ID, 0, 0x8, eui64);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read from AON memory
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param aon_address - this is the address of the memory location to read
 *
 * output parameters - None
 *
 * returns 8-bits read from given AON memory address
 */
static uint8_t dwt_dw3000_aon_read(dwchip_t *dw, uint16_t aon_address)
{
    dwt_write16bitoffsetreg(dw, AON_ADDR_ID, 0x0, aon_address); // Set short AON address for read
    dwt_write8bitoffsetreg(dw, AON_CTRL_ID, 0x0, (AON_CTRL_DCA_ENAB_BIT_MASK | AON_CTRL_DCA_READ_EN_BIT_MASK));
    dwt_write8bitoffsetreg(dw, AON_CTRL_ID, 0x0, 0x0); // Clear all enabled bits
    return dwt_read8bitoffsetreg(dw, AON_RDATA_ID, 0x0); // Return the data that was read
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to write to AON memory
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param aon_address - this is the address of the memory location to write
 * @param aon_write_data - this is the data to write
 *
 * output parameters - None
 *
 * no return value
 *
 */
static void dwt_dw3000_aon_write(dwchip_t *dw, uint16_t aon_address, uint8_t aon_write_data)
{
    uint8_t temp = 0;

    if (aon_address >= 0x100)
    {
        temp = AON_CTRL_DCA_WRITE_HI_EN_BIT_MASK;
    }
    dwt_write16bitoffsetreg(dw, AON_ADDR_ID, 0x0, aon_address); // Set AON address for write
    dwt_write8bitoffsetreg(dw, AON_WDATA_ID, 0x0, aon_write_data); // Set write data
    dwt_write8bitoffsetreg(dw, AON_CTRL_ID, 0x0, (temp | AON_CTRL_DCA_ENAB_BIT_MASK | AON_CTRL_DCA_WRITE_EN_BIT_MASK)); // Enable write
    dwt_write8bitoffsetreg(dw, AON_CTRL_ID, 0x0, 0x0); // Clear all enabled bits
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the OTP data from given address into provided array
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param address - this is the OTP address to read from
 * @param array - this is the pointer to the array into which to read the data
 * @param length - this is the number of 32 bit words to read (array needs to be at least this length)
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_otpread(dwchip_t *dw, uint16_t address, uint32_t *array, uint8_t length)
{
    int i;

    for (i = 0; i < length; i++)
    {
        array[i] = _dwt_otpread(dw, address + i);
    }

    return;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief function to read the OTP memory.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param address - address to read at
 *
 * output parameters
 *
 * returns the 32bit of read data
 */
static uint32_t _dwt_otpread(dwchip_t *dw, uint16_t address)
{
    uint32_t ret_data = 0;

    // Set manual access mode
    dwt_write16bitoffsetreg(dw, OTP_CFG_ID, 0, OTP_CFG_OTP_MAN_CTR_EN_BIT_MASK);
    // set the address
    dwt_write16bitoffsetreg(dw, OTP_ADDR_ID, 0, address);
    // Assert the read strobe
    dwt_write16bitoffsetreg(dw, OTP_CFG_ID, 0, OTP_CFG_OTP_READ_BIT_MASK);
    // attempt a read from OTP address
    ret_data = dwt_read32bitoffsetreg(dw, OTP_RDATA_ID, 0);

    // Return the 32bit of read data
    return ret_data;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief For each value to send to OTP bloc, following two register writes are required as shown below
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param val - 16-bit value to write to the OTP block
 */
static void __dwt_otp_write_wdata_id_reg(dwchip_t *dw, int16_t val)
{
    /* Pull the CS high to enable user interface for programming */
    /* 'val' is ignored in this instance by the OTP block */
    dwt_write16bitoffsetreg(dw, OTP_WDATA_ID, 0, 0x0200 | val);
    /* Send the relevant command to the OTP block */
    dwt_write16bitoffsetreg(dw, OTP_WDATA_ID, 0, 0x0000 | val);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief function to program the OTP memory.
 * Note the address is only 11 bits long.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param data - data to write to given address
 * @param address - address to write to
 *
 * output parameters
 *
 * returns None
 */
static void _dwt_otpprogword32(dwchip_t *dw, uint32_t data, uint16_t address)
{
    // uint32_t rd_buf;
    uint16_t wr_buf[4];
    // uint8_t otp_done;

    // Read current register value
    uint32_t ldo_tune = dwt_read32bitoffsetreg(dw, LDO_TUNE_HI_ID, 0);
    // Set VDDHV_TX LDO to max
    dwt_or32bitoffsetreg(dw, LDO_TUNE_HI_ID, 0, LDO_TUNE_HI_LDO_HVAUX_TUNE_BIT_MASK);

    // configure mode for programming
    dwt_write16bitoffsetreg(dw, OTP_CFG_ID, 0, 0x10 | OTP_CFG_OTP_WRITE_MR_BIT_MASK);

    // Select fast programming
    __dwt_otp_write_wdata_id_reg(dw, 0x0025);

    // Apply instruction to write the address
    __dwt_otp_write_wdata_id_reg(dw, 0x0002);
    __dwt_otp_write_wdata_id_reg(dw, 0x01fc);

    // Now sending the OTP address data (2 bytes)
    wr_buf[0] = 0x0100 | (address & 0xff);
    __dwt_otp_write_wdata_id_reg(dw, wr_buf[0]);

    // Write data (upper byte of address)
    __dwt_otp_write_wdata_id_reg(dw, 0x0100);

    // Clean up
    __dwt_otp_write_wdata_id_reg(dw, 0x0000);

    // Apply instruction  to write data
    __dwt_otp_write_wdata_id_reg(dw, 0x0002);
    __dwt_otp_write_wdata_id_reg(dw, 0x01c0);

    // Write the data
    wr_buf[0] = 0x100 | ((data >> 24) & 0xff);
    wr_buf[1] = 0x100 | ((data >> 16) & 0xff);
    wr_buf[2] = 0x100 | ((data >> 8) & 0xff);
    wr_buf[3] = 0x100 | (data & 0xff);
    __dwt_otp_write_wdata_id_reg(dw, wr_buf[3]);
    __dwt_otp_write_wdata_id_reg(dw, wr_buf[2]);
    __dwt_otp_write_wdata_id_reg(dw, wr_buf[1]);
    __dwt_otp_write_wdata_id_reg(dw, wr_buf[0]);

    // Clean up
    __dwt_otp_write_wdata_id_reg(dw, 0x0000);

    // Enter prog mode
    __dwt_otp_write_wdata_id_reg(dw, 0x003a);
    __dwt_otp_write_wdata_id_reg(dw, 0x01ff);
    __dwt_otp_write_wdata_id_reg(dw, 0x010a);
    // Clean up
    __dwt_otp_write_wdata_id_reg(dw, 0x0000);

    /*
     // Enable state/status output
     __dwt_otp_write_wdata_id_reg(0x003a);
     __dwt_otp_write_wdata_id_reg(0x01bf);
     __dwt_otp_write_wdata_id_reg(0x0100);
     */

    // Start prog mode
    __dwt_otp_write_wdata_id_reg(dw, 0x003a);
    __dwt_otp_write_wdata_id_reg(dw, 0x0101);
    dwt_write16bitoffsetreg(dw, OTP_WDATA_ID, 0, 0x0002); // Different to previous one
    dwt_write16bitoffsetreg(dw, OTP_WDATA_ID, 0, 0x0000);

    /*
     read status after programm command.
     The for loop will exit once the status indicates programming is complete or if it reaches the max 1000 iterations.
     1000 is more than sufficient for max OTP programming delay and max supported DW3000 SPI rate.
     Instead a delay of 2ms (as commented out below) can be used.
     Burn time is about 1.76ms
     */

    /*uint16_t i;

     for (i = 0; i < 1000; i++)
     {
     rd_buf = dwt_read32bitoffsetreg(dw, OTP_STATUS_ID, 0);

     if (!(rd_buf & OTP_STATUS_OTP_PROG_DONE_BIT_MASK))
     {
     #ifdef DEBUG_PRINT
     printf("otp status %x\n", rd_buf);
     #endif
     break;
     }
     }*/

    deca_sleep(2); // Uncomment this command if you don't want to use the loop above. It will take more time than the loop above.

    // Stop prog mode
    __dwt_otp_write_wdata_id_reg(dw, 0x003a);
    __dwt_otp_write_wdata_id_reg(dw, 0x0102);
    dwt_write16bitoffsetreg(dw, OTP_WDATA_ID, 0, 0x0002); // Different to previous one
    dwt_write16bitoffsetreg(dw, OTP_WDATA_ID, 0, 0x0000);

    // configure mode for reading
    dwt_write16bitoffsetreg(dw, OTP_CFG_ID, 0, 0x0000);

    // Restore LDO tune register
    dwt_write32bitoffsetreg(dw, LDO_TUNE_HI_ID, 0, ldo_tune);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to program 32-bit value into the DW3000 OTP memory.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param value - this is the 32-bit value to be programmed into OTP
 * @param address - this is the 16-bit OTP address into which the 32-bit value is programmed
 *
 * output parameters
 *
 * returns DWT_SUCCESS for success, or DWT_ERROR for error
 */
static int dwt_dw3000_otpwriteandverify(dwchip_t *dw, uint32_t value, uint16_t address)
{
    // program the word
    _dwt_otpprogword32(dw, value, address);

    // check it is programmed correctly
    if (_dwt_otpread(dw, address) == value)
    {
        return DWT_SUCCESS;
    }
    else
    {
        return DWT_ERROR;
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function puts the device into deep sleep or sleep. dwt_configuresleep() should be called first
 * to configure the sleep and on-wake/wake-up parameters
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param idle_rc - if this is set to DWT_DW_IDLE_RC, the auto INIT2IDLE bit will be cleared prior to going to sleep
 *                  thus after wake-up device will stay in IDLE_RC state
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_entersleep(dwchip_t *dw, int idle_rc)
{
    // clear auto INIT2IDLE bit if required
    if (idle_rc == DWT_DW_IDLE_RC)
    {
        dwt_and8bitoffsetreg(dw, SEQ_CTRL_ID, 0x1, (uint8_t) ~(SEQ_CTRL_AINIT2IDLE_BIT_MASK >> 8));
    }

    // Copy config to AON - upload the new configuration
    dwt_write8bitoffsetreg(dw, AON_CTRL_ID, 0, 0);
    dwt_write8bitoffsetreg(dw, AON_CTRL_ID, 0, AON_CTRL_ARRAY_SAVE_BIT_MASK);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief sets the sleep counter to new value, this function programs the sleep counter top 16-bits [27:12]
 *
 * NOTE: this function needs to be run before dwt_configuresleep
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param sleepcnt - this it value of the sleep counter to program
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_configuresleepcnt(dwchip_t *dw, uint16_t sleepcnt)
{
    dwt_dw3000_aon_write(dw, AON_SLPCNT_LO, (uint8_t)(sleepcnt));
    dwt_dw3000_aon_write(dw, AON_SLPCNT_HI, (uint8_t)(sleepcnt >> 8));
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief calibrates the local oscillator as its frequency can vary between 15 and 34kHz depending on temp and voltage
 *
 * NOTE: this function needs to be run before dwt_configuresleepcnt, so that we know what the counter units are
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * returns the number of XTAL cycles per low-power oscillator cycle. LP OSC frequency = 38.4 MHz/return value
 */
static uint16_t dwt_dw3000_calibratesleepcnt(dwchip_t *dw)
{
    uint16_t temp = 0;
    uint8_t temp2 = 0;

    // Enable VDDPLL for reference clock
    dwt_or8bitoffsetreg(dw, LDO_CTRL_ID, 0, LDO_CTRL_LDO_VDDPLL_EN_BIT_MASK);
    // Clear any previous cal settings
    temp2 = dwt_dw3000_aon_read(dw, AON_SLPCNT_CAL_CTRL) & 0xE0;
    dwt_dw3000_aon_write(dw, AON_SLPCNT_CAL_CTRL, temp2);
    // Run cal
    dwt_dw3000_aon_write(dw, AON_SLPCNT_CAL_CTRL, temp2 | 0x04);
    deca_sleep(2); // need to wait for at least 1 LP OSC period at slowest frequency of 15kHz =~ 66 us
    // Read the Cal value from AON
    temp = dwt_dw3000_aon_read(dw, AON_SLPCNT_CAL_LO);
    temp = (temp) | (dwt_dw3000_aon_read(dw, AON_SLPCNT_CAL_HI) << 8);
    // Clear cal
    dwt_dw3000_aon_write(dw, AON_SLPCNT_CAL_CTRL, temp2);
    // Disable VDDPLL for reference clock
    dwt_and8bitoffsetreg(dw, LDO_CTRL_ID, 0, (uint8_t)~LDO_CTRL_LDO_VDDPLL_EN_BIT_MASK);
    return (temp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief configures the device for both DEEP_SLEEP and SLEEP modes, and on-wake mode
 * i.e. before entering the sleep, the device should be programmed for TX or RX, then upon "waking up" the TX/RX settings
 * will be preserved and the device can immediately perform the desired action TX/RX
 *
 * NOTE: e.g. Tag operation - after deep sleep, the device needs to just load the TX buffer and send the frame
 *
 *
 *      mode:
 *      DWT_PGFCAL       0x0800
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
 * @param dw - DW3xxx chip descriptor handler.
 * @param mode - config on-wake parameters
 * @param wake - config wake up parameters
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_configuresleep(dwchip_t *dw, uint16_t mode, uint8_t wake)
{
    uint8_t temp2;
    //set LP OSC trim value to increase freq. to max
    dwt_dw3000_aon_write(dw, AON_LPOSC_TRIM, 0);

    //reduce the internal WAKEUP delays to min to minimise wakeup time/reduce current consumption
    /* NOTE: if using slow starting crystals > 1ms. Then this
     * should not be used, as the device will issue SPI_RDY before crystal is stable.
     * Should the host then issue start TX the PLL may not lock and the TX packet will not be sent.
     */
    temp2 = dwt_dw3000_aon_read(dw, AON_SLPCNT_CAL_CTRL) & 0x1F;   //<<< comment out if slow crystals
    dwt_dw3000_aon_write(dw, AON_SLPCNT_CAL_CTRL, temp2);          //<<< comment out if slow crystals

    // Add predefined sleep settings before writing the mode
    LOCAL_DATA(dw)->sleep_mode |= mode;

    dwt_write16bitoffsetreg(dw, AON_DIG_CFG_ID, 0, LOCAL_DATA(dw)->sleep_mode);

    dwt_write8bitoffsetreg(dw, ANA_CFG_ID, 0, wake); // bit 0 - SLEEP_EN, bit 1 - DEEP_SLEEP=0/SLEEP=1, bit 3 wake on CS
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function clears the AON configuration in DW3000
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_clearaonconfig(dwchip_t *dw)
{
    // Clear any AON auto download bits (as reset will trigger AON download)
    dwt_write16bitoffsetreg(dw, AON_DIG_CFG_ID, 0, 0x00);
    // Clear the wake-up configuration
    dwt_write8bitoffsetreg(dw, ANA_CFG_ID, 0, 0x00);
    // Upload the new configuration
    // Copy config to AON - upload the new configuration
    dwt_write8bitoffsetreg(dw, AON_CTRL_ID, 0, 0);
    dwt_write8bitoffsetreg(dw, AON_CTRL_ID, 0, AON_CTRL_ARRAY_SAVE_BIT_MASK);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief sets the auto TX to sleep bit. This means that after a frame
 * transmission the device will enter deep sleep mode. The dwt_configuresleep() function
 * needs to be called before this to configure the on-wake settings
 *
 * NOTE: the IRQ line has to be low/inactive (i.e. no pending events)
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param enable - 1 to configure the device to enter deep sleep after TX, 0 - disables the configuration
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_entersleepaftertx(dwchip_t *dw, int enable)
{
    // Set the auto TX -> sleep bit
    if (enable)
    {
        dwt_or16bitoffsetreg(dw, SEQ_CTRL_ID, 0, SEQ_CTRL_ATX2SLP_BIT_MASK);
    }
    else
    {
        dwt_and16bitoffsetreg(dw, SEQ_CTRL_ID, 0, (uint16_t)~SEQ_CTRL_ATX2SLP_BIT_MASK);
    }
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
 * @param dw - DW3xxx chip descriptor handler.
 * @param buff   - this is a pointer to the dummy buffer which will be used in the SPI read transaction used for the WAKE UP of the device
 * @param length - this is the length of the dummy buffer
 *
 * output parameters
 *
 * returns DWT_SUCCESS for success, or DWT_ERROR for error
 */
static int dwt_dw3000_spicswakeup(dwchip_t *dw, uint8_t *buff, uint16_t length)
{
    if (dwt_dw3000_check_dev_id(dw) != DWT_SUCCESS)
    {
        // Need to keep chip select line low for at least 500us
        dwt_readfromdevice(dw, 0x0, 0x0, length, buff); // Do a long read to wake up the chip (hold the chip select low)
        // Need 5ms for XTAL to start and stabilize (could wait for PLL lock IRQ status bit !!!)
        // NOTE: Polling of the STATUS register is not possible unless frequency is < 3MHz
        deca_sleep(5);
    }
    else
    {
        return DWT_SUCCESS;
    }
    // DEBUG - check if still in sleep mode
    if (dwt_dw3000_check_dev_id(dw))
    {
        return DWT_ERROR;
    }

    return DWT_SUCCESS;
}
#endif // WIN32

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this reads the device ID and checks if it is the right one
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * returns DWT_SUCCESS for success, or DWT_ERROR for error
 */
static int dwt_dw3000_check_dev_id(dwchip_t *dw)
{
    uint32_t dev_id;
    int ret = DWT_ERROR;

    dev_id = dwt_read32bitreg(dw, DEV_ID_ID);

    if ((dw->dwt_driver->devid & dw->dwt_driver->devmatch) == (dev_id & dw->dwt_driver->devmatch))
    {
        ret = DWT_SUCCESS;
    }

    return ret;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function enables CIA diagnostic data. When turned on the following registers will be logged:
 * IP_TOA_LO, IP_TOA_HI, STS_TOA_LO, STS_TOA_HI, STS1_TOA_LO, STS1_TOA_HI, CIA_TDOA_0, CIA_TDOA_1_PDOA, CIA_DIAG_0, CIA_DIAG_1
 *
 * input parameters
 * @param dw          :     DW3xxx chip descriptor handler.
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
static void dwt_dw3000_configciadiag(dwchip_t *dw, uint8_t enable_mask)
{
    if (enable_mask & DW_CIA_DIAG_LOG_ALL)
    {
        dwt_and8bitoffsetreg(dw, CIA_CONF_ID, 2, ~(CIA_DIAGNOSTIC_OFF));
    }
    else
    {
        dwt_or8bitoffsetreg(dw, CIA_CONF_ID, 2, CIA_DIAGNOSTIC_OFF);
    }

    dwt_write8bitoffsetreg(dw, RDB_DIAG_MODE_ID, 0, enable_mask >> 1);

    LOCAL_DATA(dw)->cia_diagnostic = enable_mask;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This call enables the auto-ACK feature. If the responseDelayTime (parameter) is 0, the ACK will be sent a.s.a.p.
 * otherwise it will be sent with a programmed delay (in symbols), max is 255.
 * NOTE: needs to have frame filtering enabled as well
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param responseDelayTime - if non-zero the ACK is sent after this delay, max is 255.
 * @param enable - enables or disables the auto-ACK feature
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_enableautoack(dwchip_t *dw, uint8_t responseDelayTime, int enable)
{
    // Set auto ACK reply delay
    dwt_write8bitoffsetreg(dw, ACK_RESP_ID, 3, responseDelayTime); // In symbols

    // Enable AUTO ACK
    if (enable)
    {
        dwt_or32bitoffsetreg(dw, SYS_CFG_ID, 0, SYS_CFG_AUTO_ACK_BIT_MASK | SYS_CFG_FAST_AAT_EN_BIT_MASK); // set the AUTO_ACK bit
    }
    else
    {
        dwt_and16bitoffsetreg(dw, SYS_CFG_ID, 0, (uint16_t)(~SYS_CFG_AUTO_ACK_BIT_MASK)); // clear the AUTO_ACK bit
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This API sends issues a command to the device that the specific RX buff is free for frame reception,
 * it will also update the dblbuffon flag/status to the next buffer
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_signal_rx_buff_free(dwchip_t *dw)
{
    dwt_writefastCMD(dw, CMD_DB_TOGGLE);

    // update the status
    if (LOCAL_DATA(dw)->dblbuffon == DBL_BUFF_ACCESS_BUFFER_1)
    {
        LOCAL_DATA(dw)->dblbuffon = DBL_BUFF_ACCESS_BUFFER_0; // next buffer is RX_BUFFER_0
    }
    else
    {
        LOCAL_DATA(dw)->dblbuffon = DBL_BUFF_ACCESS_BUFFER_1; // next buffer is RX_BUFFER_1
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This call enables the double receive buffer mode
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param dbl_buff_state - enum variable for enabling/disabling double buffering mode
 * @param dbl_buff_mode - enum variable for Receiver Auto-Re-enable
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_setdblrxbuffmode(dwchip_t *dw, dwt_dbl_buff_state_e dbl_buff_state, dwt_dbl_buff_mode_e dbl_buff_mode)
{
    uint32_t or_val = 0, and_val = (uint32_t)-1;

    if (dbl_buff_state == DBL_BUF_STATE_EN)
    {
        and_val = ~(SYS_CFG_DIS_DRXB_BIT_MASK);
        LOCAL_DATA(dw)->dblbuffon = DBL_BUFF_ACCESS_BUFFER_0; // the host will access RX_BUFFER_0 initially (on 1st reception after enable)
        // Updating indirect address here to save time setting it inside the interrupt(in order to read BUF1_RX_FINFO)..
        // Pay attention that after sleep, this register needs to be set again.
        dwt_write32bitreg(dw, INDIRECT_ADDR_B_ID, (BUF1_RX_FINFO >> 16));
        dwt_write32bitreg(dw, ADDR_OFFSET_B_ID, BUF1_RX_FINFO & 0xffff);
    }
    else
    {
        or_val = SYS_CFG_DIS_DRXB_BIT_MASK;
        LOCAL_DATA(dw)->dblbuffon = DBL_BUFF_OFF;
    }

    if (dbl_buff_mode == DBL_BUF_MODE_AUTO)
    {
        or_val |= SYS_CFG_RXAUTR_BIT_MASK;
    }
    else
    {
        and_val &= (~SYS_CFG_RXAUTR_BIT_MASK); // Clear the needed bit
    }

    dwt_and_or32bitoffsetreg(dw, SYS_CFG_ID, 0, and_val, or_val);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This sets the receiver turn on delay time after a transmission of a frame
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param rxDelayTime - (20 bits) - the delay is in UWB microseconds
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_setrxaftertxdelay(dwchip_t *dw, uint32_t rxDelayTime)
{
    uint32_t val = dwt_read32bitreg(dw, ACK_RESP_ID); // Read ACK_RESP_T_ID register

    val &= (~ACK_RESP_W4R_TIM_BIT_MASK); // Clear the timer (19:0)

    val |= (rxDelayTime & ACK_RESP_W4R_TIM_BIT_MASK); // In UWB microseconds (e.g. turn the receiver on 20uus after TX)

    dwt_write32bitoffsetreg(dw, ACK_RESP_ID, 0, val);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function checks if the IRQ line is active - this is used instead of interrupt handler
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * return value is 1 if the IRQS bit is set and 0 otherwise
 */
static uint8_t dwt_dw3000_checkirq(dwchip_t *dw)
{
    /* Reading the lower byte only is enough for this operation */
    return (dwt_read8bitoffsetreg(dw, SYS_STATUS_ID, 0) & SYS_STATUS_IRQS_BIT_MASK);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function checks if the DW3000 is in IDLE_RC state
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * return value is 1 if the IDLE_RC bit is set and 0 otherwise
 */
static uint8_t dwt_dw3000_checkidlerc(dwchip_t *dw)
{
    // deca_sleep(2); /* wait 2 ms for DW IC to get into IDLE_RC state */
    /* Poll DW IC until IDLE_RC event set. This means that DW IC is in IDLE_RC state and ready */
    uint32_t reg = ((uint32_t)dwt_read16bitoffsetreg(dw, SYS_STATUS_ID, 2) << 16);
    return ((reg & (SYS_STATUS_RCINIT_BIT_MASK)) == (SYS_STATUS_RCINIT_BIT_MASK));
}

#if DEBUG_PRINT
uint32_t status_print = 0;
uint32_t status_print2 = 1;
#endif
/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is the DW3000's general Interrupt Service Routine. It will process/report the following events:
 *          - RXFR + no data mode (through cbRxOk callback, but set datalength to 0)
 *          - RXFCG (through cbRxOk callback)
 *          - TXFRS (through cbTxDone callback)
 *          - RXRFTO/RXPTO (through cbRxTo callback)
 *          - RXPHE/RXFCE/RXRFSL/RXSFDTO/AFFREJ/LDEERR/LCSSERR (through cbRxTo cbRxErr)
 *          -
 *        For all events, corresponding interrupts are cleared and necessary resets are performed. In addition, in the RXFCG case,
 *        received frame information and frame control are read before calling the callback. If double buffering is activated, it
 *        will also toggle between reception buffers once the reception callback processing has ended.
 *
 *        /!\ This version of the ISR supports double buffering but does not support automatic RX re-enabling!
 *
 * NOTE:  In PC based system using (Cheetah or ARM) USB to SPI converter there can be no interrupts, however we still need something
 *        to take the place of it and operate in a polled way. In an embedded system this function should be configured to be triggered
 *        on any of the interrupts described above.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_isr(dwchip_t *dw)
{
	
    // Read Fast Status register
    uint8_t fstat = dwt_read8bitoffsetreg(dw, FINT_STAT_ID, 0);
    uint32_t status = dwt_read32bitreg(dw, SYS_STATUS_ID); // Read status register low 32bits
    uint8_t statusDB = 0;
	
//		decamutexoff(0);

    LOCAL_DATA(dw)->cbData.dw = dw;

#if DEBUG_PRINT
    statusDB = dwt_read8bitoffsetreg(dw, RDB_STATUS_ID, 0);
    uint32_t state1 = dwt_read32bitreg(dw, SYS_STATE_LO_ID);
    uint32_t status2 = dwt_read32bitreg(dw, SYS_STATUS_HI_ID);
    uint32_t time = dwt_readsystimestamphi32(dw);

    // printf("status %08x state %08x TX-FWTO %08x PTO-STO %08x\n", status, state1, dwt_read32bitoffsetreg(EVENT_COUNT4_ID, 0),
    // dwt_read32bitoffsetreg(EVENT_COUNT3_ID, 0), status);
    status_print2 = state1 + status + statusDB + fstat + status2;

    if (status_print != status_print2)
    {
        printf("states %08lx TX %08lx status %08lx %08lx %02x time: %08lx  DB:%d FSTAT:%02x\n", state1, dwt_read32bitoffsetreg(dw, EVC_COUNT4_ID, 0), status2,
            status, (uint8_t)statusDB, time, LOCAL_DATA(dw)->dblbuffon, fstat);
        status_print = status_print2;
    }
#endif
    LOCAL_DATA(dw)->cbData.status = status;
    if ((LOCAL_DATA(dw)->stsconfig & DWT_STS_MODE_ND) == DWT_STS_MODE_ND) // cannot use FSTAT when in no data mode...
    {

        if (status & SYS_STATUS_RXFR_BIT_MASK)
        {
            fstat |= FINT_STAT_RXOK_BIT_MASK;
        }
    }

    if (status & SYS_STATUS_CIADONE_BIT_MASK)
    {
        LOCAL_DATA(dw)->cbData.rx_flags |= DWT_CB_DATA_RX_FLAG_CIA;
    }

    // Handle System panic confirmation event
    // AES_ERR|SPICRCERR|BRNOUT|SPI_UNF|SPI_OVR|CMD_ERR|SPI_COLLISION|PLLHILO
    if (fstat & FINT_STAT_SYS_PANIC_BIT_MASK)
    {
        LOCAL_DATA(dw)->cbData.status_hi = dwt_read16bitoffsetreg(dw, SYS_STATUS_HI_ID, 0);

        // Handle SPI CRC error event, which was due to an SPI write CRC error
        // Handle SPI error events (if this has happened, the last SPI transaction has not completed correctly, the device should be reset)
        if ((LOCAL_DATA(dw)->spicrc && (LOCAL_DATA(dw)->cbData.status & SYS_STATUS_SPICRCE_BIT_MASK))
            || (LOCAL_DATA(dw)->cbData.status_hi & (SYS_STATUS_HI_SPIERR_BIT_MASK | SYS_STATUS_HI_SPI_UNF_BIT_MASK | SYS_STATUS_HI_SPI_OVF_BIT_MASK)))
        {
            dwt_write8bitoffsetreg(dw, SYS_STATUS_ID, 0, SYS_STATUS_SPICRCE_BIT_MASK);
            // Clear SPI error event bits
            dwt_write16bitoffsetreg(dw, SYS_STATUS_HI_ID, 0, (SYS_STATUS_HI_SPIERR_BIT_MASK | SYS_STATUS_HI_SPI_UNF_BIT_MASK | SYS_STATUS_HI_SPI_OVF_BIT_MASK));
            // Call the corresponding callback if present
            if (dw->callbacks.cbSPIErr != NULL)
            {
                dw->callbacks.cbSPIErr(&LOCAL_DATA(dw)->cbData);
            }
        }

        // Handle Fast CMD errors event, the means the last CMD did not execute (e.g. it was given while device was already executing previous)
        if (LOCAL_DATA(dw)->cbData.status_hi & SYS_STATUS_HI_CMD_ERR_BIT_MASK)
        {
            dwt_write16bitoffsetreg(dw, SYS_STATUS_HI_ID, 0, SYS_STATUS_HI_CMD_ERR_BIT_MASK); // Clear CMD error event bit
            // Call the corresponding callback if present
            /*if(LOCAL_DATA(dw)->cbCMDErr != NULL)
             {
             LOCAL_DATA(dw)->cbCMDErr(&LOCAL_DATA(dw)->cbData);
             }*/
        }

        // AES_ERR, BRNOUT, PLLHILO not handled here ...
    }

    // Handle TX frame sent confirmation event
    if (fstat & FINT_STAT_TXOK_BIT_MASK)
    {
        // Clear TX events after the callback - this lets the host schedule another TX/RX inside the callback
        dwt_write8bitoffsetreg(dw, SYS_STATUS_ID, 0, (uint8_t)SYS_STATUS_ALL_TX); // Clear TX event bits to clear the interrupt

        // Call the corresponding callback if present
        if (dw->callbacks.cbTxDone != NULL)
        {
            dw->callbacks.cbTxDone(&LOCAL_DATA(dw)->cbData);
        }
    }

    // SPI ready and IDLE_RC bit gets set when device powers on, or on wake up
    if (fstat & FINT_STAT_SYS_EVENT_BIT_MASK)
    {
        // LOCAL_DATA(dw)->cbData.status_hi = dwt_read16bitreg(SYS_STATUS_HI_ID);

        // Call the corresponding callback if present
        if (dw->callbacks.cbSPIRdy != NULL)
        {
            dw->callbacks.cbSPIRdy(&LOCAL_DATA(dw)->cbData);
        }
        // Clear SPI RDY events after the callback - this lets the host read the SYS_STATUS register inside the callback
        // Clear the bit to clear the interrupt
        dwt_write16bitoffsetreg(dw, SYS_STATUS_ID, 2, (uint16_t)((SYS_STATUS_RCINIT_BIT_MASK | SYS_STATUS_SPIRDY_BIT_MASK) >> 16));

        // VTDET, GPIO, not handled here ...
    }

    // Handle RX ok events
    if (fstat & FINT_STAT_RXOK_BIT_MASK)
    {
        uint32_t cia_err = 0;

        LOCAL_DATA(dw)->cbData.rx_flags = 0;

        if (LOCAL_DATA(dw)->dblbuffon) // if in double buffer mode
        {
            statusDB = dwt_read8bitoffsetreg(dw, RDB_STATUS_ID, 0);

            // If accessing the second buffer (RX_BUFFER_B then read second nibble of the DB status reg)
            if (LOCAL_DATA(dw)->dblbuffon == DBL_BUFF_ACCESS_BUFFER_1)
            {
                statusDB >>= 4;
            }
            // setting the relevant bits in the main status register according to DB status register
            if (statusDB & RDB_STATUS_RXFCG0_BIT_MASK)
            {
                status |= SYS_STATUS_RXFCG_BIT_MASK;
            }
            if (statusDB & RDB_STATUS_RXFR0_BIT_MASK)
            {
                status |= SYS_STATUS_RXFR_BIT_MASK;
            }
            if (statusDB & RDB_STATUS_CIADONE0_BIT_MASK)
            {
                status |= SYS_STATUS_CIADONE_BIT_MASK;
            }
        }
        // update the status based on the DB RX events
        LOCAL_DATA(dw)->cbData.status = status;
        // clear LDE error (as we do not want to go back into cbRxErr)
        if (status & SYS_STATUS_CIAERR_BIT_MASK)
        {
            LOCAL_DATA(dw)->cbData.rx_flags |= DWT_CB_DATA_RX_FLAG_CER;
            cia_err = SYS_STATUS_CIAERR_BIT_MASK;
        }
        else
        {
            if (status & SYS_STATUS_CIADONE_BIT_MASK)
            {
                LOCAL_DATA(dw)->cbData.rx_flags |= DWT_CB_DATA_RX_FLAG_CIA;
            }
        }

        if (status & SYS_STATUS_CPERR_BIT_MASK)
        {
            LOCAL_DATA(dw)->cbData.rx_flags |= DWT_CB_DATA_RX_FLAG_CPER;
            cia_err |= SYS_STATUS_CPERR_BIT_MASK;
        }

        // When using No Data STS mode we do not get RXFCG but RXFR
        if ((status & SYS_STATUS_RXFR_BIT_MASK) && ((LOCAL_DATA(dw)->stsconfig & DWT_STS_MODE_ND) == DWT_STS_MODE_ND))
        {
            LOCAL_DATA(dw)->cbData.rx_flags |= DWT_CB_DATA_RX_FLAG_ND;
            LOCAL_DATA(dw)->cbData.datalength = 0;

            cia_err |= SYS_STATUS_RXFCE_BIT_MASK; // Clear FCE
        }
        else
        {
            // Handle RX good frame event
            if (status & SYS_STATUS_RXFCG_BIT_MASK)
            {
                uint16_t finfo16 = dwt_dw3000_getframelength(dw);

                // Report ranging bit
                if (finfo16 & RX_FINFO_RNG_BIT_MASK)
                {
                    LOCAL_DATA(dw)->cbData.rx_flags |= DWT_CB_DATA_RX_FLAG_RNG;
                }
            }
        }

        dwt_write32bitreg(dw, SYS_STATUS_ID, cia_err | SYS_STATUS_ALL_RX_GOOD); // Clear all status bits relating to good reception

        // Call the corresponding callback if present
        if (dw->callbacks.cbRxOk != NULL)
        {
            dw->callbacks.cbRxOk(&LOCAL_DATA(dw)->cbData);
        }

        if (LOCAL_DATA(dw)->dblbuffon) // check if in double buffer mode and if so which buffer host is currently accessing
        {
            // Free up the current buffer - let the device know that it can receive into this buffer again
            dwt_dw3000_signal_rx_buff_free(dw);
        }

        LOCAL_DATA(dw)->cbData.rx_flags = 0;
    }

    // RXFCE&~DISFCE|RXPHE|RXFSL|ARFE|RXSTO|RXOVRR. Real errored frame received, so ignore FCE if disabled
    // Handle RX errors events
    if (fstat & FINT_STAT_RXERR_BIT_MASK)
    {
#if DEBUG_PRINT
        if (status & SYS_STATUS_ARFE_BIT_MASK)
        {
            uint8_t temp[20], i;
            dwt_readfromdevice(dw, RX_BUFFER_0_ID, 0, 20, temp);
            printf("FINFO %08x \n", dwt_read16bitoffsetreg(dw, RX_FINFO_ID, 0) & RX_FINFO_RXFLEN_BIT_MASK);
            for (i = 0; i < 20; i++)
            {
                printf("%02x ", temp[i]);
            }
            printf("\n");
        }
#endif
        // Clear RX error events before the callback - this lets the host renable the receiver inside the callback
        dwt_write32bitoffsetreg(dw, SYS_STATUS_ID, 0, SYS_STATUS_ALL_RX_ERR | SYS_STATUS_CIADONE_BIT_MASK); // Clear RX error event bits, and CIADONE is set

        // Call the corresponding callback if present
        if (dw->callbacks.cbRxErr != NULL)
        {
            dw->callbacks.cbRxErr(&LOCAL_DATA(dw)->cbData);
        }

        LOCAL_DATA(dw)->cbData.rx_flags = 0;
    }

    // Handle RX Timeout event (PTO and FWTO)
    if (fstat & FINT_STAT_RXTO_BIT_MASK)
    {
        // Clear RX TO events before the callback - this lets the host renable the receiver inside the callback
        // Clear RX timeout event bits (PTO, RFTO), and CIADONE is set
        dwt_write32bitoffsetreg(dw, SYS_STATUS_ID, 0, SYS_STATUS_ALL_RX_TO | SYS_STATUS_CIADONE_BIT_MASK);

        // Call the corresponding callback if present
        if (dw->callbacks.cbRxTo != NULL)
        {
            dw->callbacks.cbRxTo(&LOCAL_DATA(dw)->cbData);
        }

        LOCAL_DATA(dw)->cbData.rx_flags = 0;
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to set up Tx/Rx GPIOs which could be used to control LEDs
 * Note: not completely IC dependent, also needs board with LEDS fitted on right I/O lines
 *       this function enables GPIOs 2 and 3 which are connected to LED3 and LED4 on EVB1000
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param mode - this is a bit field interpreted as follows:
 *          - bit 0: 1 to enable LEDs, 0 to disable them
 *          - bit 1: 1 to make LEDs blink once on init. Only valid if bit 0 is set (enable LEDs)
 *          - bit 2 to 7: reserved
 *
 * output parameters none
 *
 * no return value
 */
static void dwt_dw3000_setleds(dwchip_t *dw, uint8_t mode)
{
    uint32_t reg;
    if (mode & DWT_LEDS_ENABLE)
    {
        // Set up MFIO for LED output.
        dwt_modify32bitoffsetreg(dw, GPIO_MODE_ID, 0, ~(GPIO_MODE_MSGP3_MODE_BIT_MASK | GPIO_MODE_MSGP2_MODE_BIT_MASK), (GPIO_PIN2_RXLED | GPIO_PIN3_TXLED));

        // Enable LP Oscillator to run from counter and turn on de-bounce clock.
        dwt_or32bitoffsetreg(dw, CLK_CTRL_ID, 0, (CLK_CTRL_GPIO_DCLK_EN_BIT_MASK | CLK_CTRL_LP_CLK_EN_BIT_MASK));

        // Enable LEDs to blink and set default blink time.
        reg = LED_CTRL_BLINK_EN_BIT_MASK | DWT_LEDS_BLINK_TIME_DEF;
        // Make LEDs blink once if requested.
        if (mode & DWT_LEDS_INIT_BLINK)
        {
            reg |= LED_CTRL_FORCE_TRIGGER_BIT_MASK;
        }
        dwt_write32bitreg(dw, LED_CTRL_ID, reg);
        // Clear force blink bits if needed.
        if (mode & DWT_LEDS_INIT_BLINK)
        {
            reg &= (~LED_CTRL_FORCE_TRIGGER_BIT_MASK);
            dwt_write32bitreg(dw, LED_CTRL_ID, reg);
        }
    }
    else
    {
        // Clear the GPIO bits that are used for LED control.
        dwt_and32bitoffsetreg(dw, GPIO_MODE_ID, 0, ~(GPIO_MODE_MSGP2_MODE_BIT_MASK | GPIO_MODE_MSGP3_MODE_BIT_MASK));
        dwt_and16bitoffsetreg(dw, LED_CTRL_ID, 0, (uint16_t)~LED_CTRL_BLINK_EN_BIT_MASK);
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief function to enable/disable clocks to particular digital blocks/system
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param clocks - set of clocks to enable/disable
 *
 * output parameters none
 *
 * no return value
 */
static void dwt_dw3000_force_clocks(dwchip_t *dw, int clocks)
{
    if (clocks == FORCE_CLK_SYS_TX)
    {
        uint16_t regvalue0 = CLK_CTRL_TX_BUF_CLK_ON_BIT_MASK | CLK_CTRL_RX_BUF_CLK_ON_BIT_MASK;

        // SYS_CLK_SEL = PLL
        regvalue0 |= ((uint16_t)FORCE_SYSCLK_PLL) << CLK_CTRL_SYS_CLK_SEL_BIT_OFFSET;

        // TX_CLK_SEL = ON
        regvalue0 |= ((uint16_t)FORCE_CLK_PLL) << CLK_CTRL_TX_CLK_SEL_BIT_OFFSET;

        dwt_write16bitoffsetreg(dw, CLK_CTRL_ID, 0x0, regvalue0);
    }

    if (clocks == FORCE_CLK_AUTO)
    {
        // Restore auto clock mode
        // we only need to restore the low 16 bits as they are the only ones to change as a result of  FORCE_CLK_SYS_TX
        dwt_write16bitoffsetreg(dw, CLK_CTRL_ID, 0x0, (uint16_t)DWT_AUTO_CLKS);
    }

} // end dwt_dw3000_force_clocks()

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This API function configures the reference time used for relative timing of delayed sending and reception.
 * The value is at a 8ns resolution.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param reftime - the reference time (which together with DX_TIME or TX timestamp or RX timestamp time is used to define a
 * transmission time or delayed RX on time)
 *
 * output parameters none
 *
 * no return value
 */
static void dwt_dw3000_setreferencetrxtime(dwchip_t *dw, uint32_t reftime)
{
    dwt_write32bitoffsetreg(dw, DREF_TIME_ID, 0, reftime); // Note: bit 0 of this register is ignored
} // end dwt_dw3000_setreferencetrxtime()

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This API function configures the delayed transmit time or the delayed RX on time
 * The value is at a 8ns resolution.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param starttime - the TX/RX start time (the 32 bits should be the high 32 bits of the system time at which to send the message,
 * or at which to turn on the receiver)
 *
 * output parameters none
 *
 * no return value
 */
static void dwt_dw3000_setdelayedtrxtime(dwchip_t *dw, uint32_t starttime)
{
    dwt_write32bitoffsetreg(dw, DX_TIME_ID, 0, starttime); // Note: bit 0 of this register is ignored
} // end dwt_dw3000_setdelayedtrxtime()

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This call initiates the transmission, input parameter indicates which TX mode is used see below
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param mode - if mode = DWT_START_TX_IMMEDIATE - immediate TX (no response expected)
 *               if mode = DWT_START_TX_DELAYED - delayed TX (no response expected)  at specified time (time in DX_TIME register)
 *               if mode = DWT_START_TX_DLY_REF - delayed TX (no response expected)  at specified time (time in DREF_TIME register + any time in DX_TIME
 * register) if mode = DWT_START_TX_DLY_RS  - delayed TX (no response expected)  at specified time (time in RX_TIME_0 register + any time in DX_TIME register)
 *               if mode = DWT_START_TX_DLY_TS  - delayed TX (no response expected)  at specified time (time in TX_TIME_LO register + any time in DX_TIME
 * register) if mode = DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED - immediate TX (response expected - so the receiver will be automatically turned on after
 * TX is done) if mode = DWT_START_TX_DELAYED/DLY_* | DWT_RESPONSE_EXPECTED - delayed TX (response expected - so the receiver will be automatically turned on
 * after TX is done) if mode = DWT_START_TX_CCA - Send the frame if no preamble detected within PTO time if mode = DWT_START_TX_CCA  | DWT_RESPONSE_EXPECTED -
 * Send the frame if no preamble detected within PTO time and then enable RX* output parameters
 *
 * returns DWT_SUCCESS for success, or DWT_ERROR for error (e.g. a delayed transmission will be cancelled if the delayed time has passed)
 */
static int dwt_dw3000_starttx(dwchip_t *dw, uint8_t mode, dwt_tx_start_status_t *status)
{
    int retval = DWT_SUCCESS;
    uint32_t checkTxOK = 0;
    uint32_t sys_state;

    if ((mode & DWT_START_TX_DELAYED) || (mode & DWT_START_TX_DLY_REF) || (mode & DWT_START_TX_DLY_RS) || (mode & DWT_START_TX_DLY_TS))
    {
        if (mode & DWT_START_TX_DELAYED) // delayed TX
        {
            if (status != NULL) {
                status->command_time_hi = dwt_dw3000_readsystimehi32(dw);
                status->command_issued = 1U;
            }
            if (mode & DWT_RESPONSE_EXPECTED)
            {
                dwt_writefastCMD(dw, CMD_DTX_W4R);
            }
            else
            {
                dwt_writefastCMD(dw, CMD_DTX);
            }
        }
        else if (mode & DWT_START_TX_DLY_RS) // delayed TX WRT RX timestamp
        {
            if (mode & DWT_RESPONSE_EXPECTED)
            {
                dwt_writefastCMD(dw, CMD_DTX_RS_W4R);
            }
            else
            {
                dwt_writefastCMD(dw, CMD_DTX_RS);
            }
        }
        else if (mode & DWT_START_TX_DLY_TS) // delayed TX WRT TX timestamp
        {
            if (mode & DWT_RESPONSE_EXPECTED)
            {
                dwt_writefastCMD(dw, CMD_DTX_TS_W4R);
            }
            else
            {
                dwt_writefastCMD(dw, CMD_DTX_TS);
            }
        }
        else // delayed TX WRT reference time
        {
            if (mode & DWT_RESPONSE_EXPECTED)
            {
                dwt_writefastCMD(dw, CMD_DTX_REF_W4R);
            }
            else
            {
                dwt_writefastCMD(dw, CMD_DTX_REF);
            }
        }

        checkTxOK = dwt_read32bitoffsetreg(dw, SYS_STATUS_ID, 0);
        if (status != NULL)
            status->sys_status = checkTxOK;
        if ((checkTxOK & (SYS_STATUS_HPDWARN_BIT_MASK >> 0)) == 0) // Transmit Delayed Send set over Half a Period away.
        {
            sys_state = dwt_read32bitreg(dw, SYS_STATE_LO_ID);
            if (status != NULL)
                status->sys_state = sys_state;
            if (sys_state == DW_SYS_STATE_TXERR)
            {
                dwt_writefastCMD(dw, CMD_TXRXOFF);
                retval = DWT_ERROR; // Failed !
            }
            else
            {
                retval = DWT_SUCCESS; // All okay
            }
        }
        else
        {
            if (status != NULL)
                status->sys_state = dwt_read32bitreg(dw, SYS_STATE_LO_ID);
            dwt_writefastCMD(dw, CMD_TXRXOFF);
            retval = DWT_ERROR; // Failed !

            // optionally could return error, and still send the frame at indicated time
            // then if the application want to cancel the sending this can be done in a separate command.
        }
    }
    else if (mode & DWT_START_TX_CCA)
    {
        if (mode & DWT_RESPONSE_EXPECTED)
        {
            dwt_writefastCMD(dw, CMD_CCA_TX_W4R);
        }
        else
        {
            dwt_writefastCMD(dw, CMD_CCA_TX);
        }
    }
    else
    {
        if (mode & DWT_RESPONSE_EXPECTED)
        {
            dwt_writefastCMD(dw, CMD_TX_W4R);
        }
        else
        {
            dwt_writefastCMD(dw, CMD_TX);
        }
    }

    return retval;

} // end dwt_dw3000_starttx()

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to turn off the transceiver
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_forcetrxoff(dwchip_t *dw)
{
    // check if in TX or RX state before forcing device into IDLE state
    if (!(dwt_read8bitoffsetreg(dw, SYS_STATE_LO_ID, 2) <= DW_SYS_STATE_IDLE))
    {
        decaIrqStatus_t stat;

        // Need to beware of interrupts occurring in the middle of following command cycle
        // We can disable the radio, but before the status is cleared an interrupt can be set (e.g. the
        // event has just happened before the radio was disabled)
        // thus we need to disable interrupt during this operation
        stat = decamutexon();

        dwt_writefastCMD(dw, CMD_TXRXOFF);

        // Enable/restore interrupts again...
        decamutexoff(stat);
    }
    // else device is already in IDLE or IDLE_RC ... must not force to IDLE if in IDLE_RC
} // end deviceforcetrxoff()

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief enable/disable and configure SNIFF mode.
 *
 * SNIFF mode is a low-power reception mode where the receiver is sequenced on and off instead of being on all the time.
 * The time spent in each state (on/off) is specified through the parameters below.
 * See DW3000 User Manual section 4.5 "Low-Power SNIFF mode" for more details.
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param enable - 1 to enable SNIFF mode, 0 to disable. When 0, all other parameters are not taken into account.
 * @param timeOn - duration of receiver ON phase, expressed in multiples of PAC size. The counter automatically adds 1 PAC
 *                 size to the value set. Min value that can be set is 1 (i.e. an ON time of 2 PAC size), max value is 15.
 * @param timeOff - duration of receiver OFF phase, expressed in multiples of 128/125 µs (~1 µs). Max value is 255.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_setsniffmode(dwchip_t *dw, int enable, uint8_t timeOn, uint8_t timeOff)
{
    if (enable)
    {
        /* Configure ON/OFF times and enable PLL2 on/off sequencing by SNIFF mode. */
        uint16_t sniff_reg = (((uint16_t)timeOff << 8) | timeOn) & (RX_SNIFF_SNIFF_OFF_BIT_MASK | RX_SNIFF_SNIFF_ON_BIT_MASK);
        dwt_write16bitoffsetreg(dw, RX_SNIFF_ID, 0, sniff_reg);
    }
    else
    {
        /* Clear ON/OFF times and disable PLL2 on/off sequencing by SNIFF mode. */
        dwt_write16bitoffsetreg(dw, RX_SNIFF_ID, 0, 0x0000);
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This call turns on the receiver, can be immediate or delayed (depending on the mode parameter). In the case of a
 * "late" error the receiver will only be turned on if the DWT_IDLE_ON_DLY_ERR is not set.
 * The receiver will stay turned on, listening to any messages until
 * it either receives a good frame, an error (CRC, PHY header, Reed Solomon) or  it times out (SFD, Preamble or Frame).
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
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
static int dwt_dw3000_rxenable(dwchip_t *dw, int mode)
{
    uint8_t temp1;

    if (mode == DWT_START_RX_IMMEDIATE)
    {
        dwt_writefastCMD(dw, CMD_RX);
    }
    else // delayed RX
    {
        switch (mode & ~DWT_IDLE_ON_DLY_ERR)
        {
        case DWT_START_RX_DELAYED:
            dwt_writefastCMD(dw, CMD_DRX);
            break;
        case DWT_START_RX_DLY_REF:
            dwt_writefastCMD(dw, CMD_DRX_REF);
            break;
        case DWT_START_RX_DLY_RS:
            dwt_writefastCMD(dw, CMD_DRX_RS);
            break;
        case DWT_START_RX_DLY_TS:
            dwt_writefastCMD(dw, CMD_DRX_TS);
            break;
        default:
            return DWT_ERROR; // return error
        }

        temp1 = dwt_read8bitoffsetreg(dw, SYS_STATUS_ID, 3); // Read 1 byte at offset 3 to get the 4th byte out of 5
        if ((temp1 & (SYS_STATUS_HPDWARN_BIT_MASK >> 24)) != 0) // if delay has passed do immediate RX on unless DWT_IDLE_ON_DLY_ERR is true
        {
            dwt_writefastCMD(dw, CMD_TXRXOFF);

            if ((mode & DWT_IDLE_ON_DLY_ERR) == 0) // if DWT_IDLE_ON_DLY_ERR not set then re-enable receiver
            {
                dwt_writefastCMD(dw, CMD_RX);
            }
            return DWT_ERROR; // return warning indication
        }
    }

    return DWT_SUCCESS;
} // end dwt_rxenable()

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This call enables RX timeout (SY_STAT_RFTO event)
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param time - how long the receiver remains on from the RX enable command
 *               The time parameter used here is in 1.0256 us (512/499.2MHz) units
 *               If set to 0 the timeout is disabled.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_setrxtimeout(dwchip_t *dw, uint32_t time)
{
    if (time > 0)
    {
        dwt_write32bitoffsetreg(dw, RX_FWTO_ID, 0, time);

        dwt_or16bitoffsetreg(dw, SYS_CFG_ID, 0, SYS_CFG_RXWTOE_BIT_MASK); // set the RX FWTO bit
    }
    else
    {
        dwt_and16bitoffsetreg(dw, SYS_CFG_ID, 0, (uint16_t)(~SYS_CFG_RXWTOE_BIT_MASK)); // clear the RX FWTO bit
    }
} // end dwt_setrxtimeout()

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This call enables preamble timeout (SY_STAT_RXPTO event)
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param  timeout - Preamble detection timeout, expressed in multiples of PAC size. The counter automatically adds 1 PAC
 *                   size to the value set. Min value that can be set is 1 (i.e. a timeout of 2 PAC size).
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_setpreambledetecttimeout(dwchip_t *dw, uint16_t timeout)
{
    dwt_write16bitoffsetreg(dw, DTUNE1_ID, 0, timeout);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function enables the specified events to trigger an interrupt.
 * The following events can be found in SYS_ENABLE_LO and SYS_ENABLE_HI registers.
 *
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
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
static void dwt_dw3000_setinterrupt(dwchip_t *dw, uint32_t bitmask_lo, uint32_t bitmask_hi, dwt_INT_options_e INT_options)
{
    decaIrqStatus_t stat;

    // Need to beware of interrupts occurring in the middle of following read modify write cycle
    stat = decamutexon();

    if (INT_options == DWT_ENABLE_INT_ONLY)
    {
        dwt_write32bitreg(dw, SYS_ENABLE_LO_ID, bitmask_lo); // New value
        dwt_write32bitreg(dw, SYS_ENABLE_HI_ID, bitmask_hi); // New value
    }
    else
    {
        if (INT_options == DWT_ENABLE_INT)
        {
            dwt_or32bitoffsetreg(dw, SYS_ENABLE_LO_ID, 0, bitmask_lo); // Set the bits
            dwt_or32bitoffsetreg(dw, SYS_ENABLE_HI_ID, 0, bitmask_hi); // Set the bits
        }
        else
        {
            dwt_and32bitoffsetreg(dw, SYS_ENABLE_LO_ID, 0, (uint32_t)(~bitmask_lo)); // Clear the bits
            dwt_and32bitoffsetreg(dw, SYS_ENABLE_HI_ID, 0, (uint32_t)(~bitmask_hi)); // Clear the bits
        }
    }

    /*Clearing any existing events which can give rise to interrupts*/
    dwt_write32bitreg(dw, SYS_STATUS_ID, dwt_read32bitreg(dw, SYS_ENABLE_LO_ID));
    dwt_write32bitreg(dw, SYS_STATUS_HI_ID, dwt_read32bitreg(dw, SYS_ENABLE_HI_ID));

    decamutexoff(stat);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to enable/disable the event counter in the IC
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param - enable - 1 enables (and reset), 0 disables the event counters
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_configeventcounters(dwchip_t *dw, int enable)
{
    // Need to clear and disable, can't just clear
    dwt_write8bitoffsetreg(dw, EVC_CTRL_ID, 0x0, (uint8_t)(EVC_CTRL_EVC_CLR_BIT_MASK));

    if (enable)
    {
        dwt_write8bitoffsetreg(dw, EVC_CTRL_ID, 0x0, (uint8_t)(EVC_CTRL_EVC_EN_BIT_MASK)); // Enable
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to read the event counters in the IC
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param counters - pointer to the dwt_deviceentcnts_t structure which will hold the read data
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_readeventcounters(dwchip_t *dw, dwt_deviceentcnts_t *counters)
{
    uint32_t temp;

    temp = dwt_read32bitoffsetreg(dw, EVC_COUNT0_ID, 0); // Read sync loss (27-16), PHE (11-0)
    counters->PHE = temp & 0xFFF;
    counters->RSL = (temp >> 16) & 0xFFF;

    temp = dwt_read32bitoffsetreg(dw, EVC_COUNT1_ID, 0); // Read CRC bad (27-16), CRC good (11-0)
    counters->CRCG = temp & 0xFFF;
    counters->CRCB = (temp >> 16) & 0xFFF;

    temp = dwt_read32bitoffsetreg(dw, EVC_COUNT2_ID, 0); // Overruns (23-16), address errors (7-0)
    counters->ARFE = (uint8_t)temp;
    counters->OVER = (uint8_t)(temp >> 16);

    temp = dwt_read32bitoffsetreg(dw, EVC_COUNT3_ID, 0); // Read PTO (27-16), SFDTO (11-0)
    counters->PTO = (temp >> 16) & 0xFFF;
    counters->SFDTO = temp & 0xFFF;

    temp = dwt_read32bitoffsetreg(dw, EVC_COUNT4_ID, 0); // Read TXFRAME (27-16), RX TO (7-0)
    counters->TXF = (temp >> 16) & 0xFFF;
    counters->RTO = (uint8_t)temp;

    temp = dwt_read32bitoffsetreg(dw, EVC_COUNT5_ID, 0); // Read half period warning (7-0) events
    counters->HPW = (uint8_t)temp;
    counters->CRCE = (uint8_t)(temp >> 16); // SPI CRC errors (23-16) warning events

    temp = dwt_read32bitoffsetreg(dw, EVC_COUNT6_ID, 0); // Preamble rejections (11-0) events
    counters->PREJ = temp & 0xFFF;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function resets the DW3000
 *
 * NOTE: SPI rate must be <= 7MHz before a call to this function as the device will use FOSC/4 as part of internal reset
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_softreset(dwchip_t *dw)
{
    // clear any AON configurations (this will leave the device at FOSC/4, thus we need low SPI rate)
    dwt_dw3000_clearaonconfig(dw);

    // make sure the new AON array config has been set
    deca_sleep(1);

    // need to make sure clock is not PLL as the PLL will be switched off as part of reset
    dwt_or8bitoffsetreg(dw, CLK_CTRL_ID, 0, FORCE_SYSCLK_FOSC);

    // Reset HIF, TX, RX and PMSC
    dwt_write8bitoffsetreg(dw, SOFT_RST_ID, 0, DWT_RESET_ALL);

    // DW3000 needs a 10us sleep to let clk PLL lock after reset - the PLL will automatically lock after the reset
    // Could also have polled the PLL lock flag, but then the SPI needs to be <= 7MHz !! So a simple delay is easier
    deca_sleep(1);

    _dwt_localstruct_init(LOCAL_DATA(dw));
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This is used to adjust the crystal frequency
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param value - crystal trim value (in range 0x0 to 0x3F) 64 steps  (~1.65ppm per step)
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_setxtaltrim(dwchip_t *dw, uint8_t value)
{
    value &= XTAL_TRIM_BIT_MASK;
    LOCAL_DATA(dw)->init_xtrim = value;
    dwt_write8bitoffsetreg(dw, XTAL_ID, 0, value);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function returns the current value of XTAL trim that has been applied. Following dwt_initialise this will
 *        be either the value read in OTP memory or a default value.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * returns the XTAL trim value set upon initialisation
 */
static uint8_t dwt_dw3000_getxtaltrim(dwchip_t *dw)
{
    return LOCAL_DATA(dw)->init_xtrim;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function will disable TX LDOs and allow TX blocks to be manually turned off by dwt_disable_rftx_blocks
 *
 * input parameters
 * @param[in] dw - DW3xxx chip descriptor handler.
 * @param[in] switch_config - specifies whether the switch needs to be restored to auto.
 *
 * output parameters
 * None
 *
 */
static void dwt_dw3000_disable_rf_tx(dwchip_t *dw, uint8_t switch_config)
{
    // Turn off TX LDOs
    dwt_write32bitoffsetreg(dw, LDO_CTRL_ID, 0, 0x00000000);

    // Disable RF blocks for TX (configure RF_ENABLE_ID reg)
    dwt_write32bitoffsetreg(dw, RF_ENABLE_ID, 0, 0x00000000);

    if (switch_config)
    {
        // Restore the TXRX switch to auto
        dwt_write32bitoffsetreg(dw, RF_SWITCH_CTRL_ID, 0x0, TXRXSWITCH_AUTO);
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function will enable TX LDOs and allow TX blocks to be manually turned on by
 *        dwt_dw3000_enable_rftx_blocks for a given channel.
 *
 * input parameters
 * @param[in] dw - DW3xxx chip descriptor handler.
 * @param[in] switch_config - specifies whether the switch needs to be configured for TX
 *
 * output parameters
 *
 */
static void dwt_dw3000_enable_rf_tx(dwchip_t *dw, uint8_t switch_control)
{
    // Turn on TX LDOs
    dwt_or32bitoffsetreg(dw, LDO_CTRL_ID, 0, (LDO_CTRL_LDO_VDDHVTX_VREF_BIT_MASK | LDO_CTRL_LDO_VDDHVTX_EN_BIT_MASK));
    dwt_or32bitoffsetreg(dw, LDO_CTRL_ID, 0,
        (LDO_CTRL_LDO_VDDTX2_VREF_BIT_MASK | LDO_CTRL_LDO_VDDTX1_VREF_BIT_MASK | LDO_CTRL_LDO_VDDTX2_EN_BIT_MASK | LDO_CTRL_LDO_VDDTX1_EN_BIT_MASK));

    // Enable RF blocks for TX (configure RF_ENABLE_ID reg)
    dwt_or32bitoffsetreg(dw, RF_ENABLE_ID, 0,
        (RF_ENABLE_TX_SW_EN_BIT_MASK | RF_ENABLE_TX_CH5_BIT_MASK | RF_ENABLE_TX_EN_BIT_MASK | RF_ENABLE_TX_EN_BUF_BIT_MASK | RF_ENABLE_TX_BIAS_EN_BIT_MASK));

    if (switch_control)
    {
        // configure the TXRX switch for TX mode
        dwt_write32bitoffsetreg(dw, RF_SWITCH_CTRL_ID, 0x0, TXRXSWITCH_TX);
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function will enable a repeated continuous waveform on the device
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param cw_enable: CW mode enable
 * @param cw_mode_config: CW configuration mode.
 *
 * output parameters:
 *
 */
static void dwt_dw3000_repeated_cw(dwchip_t *dw, int cw_enable, int cw_mode_config)
{
    // Turn off TX Seq
    dwt_dw3000_setfinegraintxseq(dw, 0);

    if (cw_mode_config > 0xF)
    {
        cw_mode_config = 0xF;
    }
    if ((cw_enable > 3) || (cw_enable < 1))
    {
        cw_enable = 4;
    }

    dwt_write32bitoffsetreg(dw, TX_TEST_ID, 0x0, 0x10 >> cw_enable);
    dwt_write32bitoffsetreg(dw, PG_TEST_ID, 0x0, cw_mode_config << ((cw_enable - 1) * 4));
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function disables repeated frames from being generated.
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters:
 * None
 *
 * No return value
 */
static void dwt_dw3000_stop_repeated_frames(dwchip_t *dw)
{
    // Disable repeated frames
    dwt_and8bitoffsetreg(dw, TEST_CTRL0_ID, 0x0, (uint8_t)(~TEST_CTRL0_TX_PSTM_BIT_MASK));
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function enables repeated frames to be generated given a frame repetition rate.
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param framerepetitionrate - Value specifying the rate at which frames will be repeated.
 *                            If the value is less than the frame duration, the frames are sent
 *                            back-to-back.
 *
 * output parameters:
 * None
 *
 * No return value
 */
static void dwt_dw3000_repeated_frames(dwchip_t *dw, uint32_t framerepetitionrate)
{
    // Enable repeated frames
    dwt_or8bitoffsetreg(dw, TEST_CTRL0_ID, 0x0, TEST_CTRL0_TX_PSTM_BIT_MASK);

    if (framerepetitionrate < 2)
    {
        framerepetitionrate = 2;
    }
    dwt_write32bitreg(dw, DX_TIME_ID, framerepetitionrate);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function disables the automatic sequencing of the tx-blocks.
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters:
 * None
 *
 * No return value
 */
static void dwt_dw3000_enable_rftx_blocks(dwchip_t *dw)
{
    dwt_or32bitoffsetreg(dw, RF_CTRL_MASK_ID, 0,
        (RF_ENABLE_TX_SW_EN_BIT_MASK | RF_ENABLE_TX_CH5_BIT_MASK | RF_ENABLE_TX_EN_BIT_MASK | RF_ENABLE_TX_EN_BUF_BIT_MASK | RF_ENABLE_TX_BIAS_EN_BIT_MASK));
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function enables the automatic sequencing of the tx-blocks
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters:
 * None
 *
 * No return value
 */
static void dwt_dw3000_disable_rftx_blocks(dwchip_t *dw)
{
    dwt_write32bitoffsetreg(dw, RF_CTRL_MASK_ID, 0, 0x00000000);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function sets the DW3000 to transmit cw signal
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_configcwmode(dwchip_t *dw)
{
    dwt_dw3000_enable_rf_tx(dw, 1);
    dwt_dw3000_enable_rftx_blocks(dw);
    dwt_dw3000_force_clocks(dw, FORCE_CLK_SYS_TX);
    dwt_dw3000_repeated_cw(dw, 1, 0xF); // PulseGen Channel 1, full power
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function sets the DW3000 to continuous tx frame mode for regulatory approvals testing.
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param framerepetitionrate - This is a 32-bit value that is used to set the interval between transmissions.
 *  The minimum value is 2. The units are approximately 4 ns. (or more precisely 512/(499.2e6*256) seconds)).
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_configcontinuousframemode(dwchip_t *dw, uint32_t framerepetitionrate)
{
    // NOTE: dwt_configure and dwt_configuretxrf must be called before a call to this API
    dwt_dw3000_enable_rf_tx(dw, 1);
    dwt_dw3000_enable_rftx_blocks(dw);
    dwt_dw3000_force_clocks(dw, FORCE_CLK_SYS_TX);
    dwt_dw3000_repeated_frames(dw, framerepetitionrate);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function stops the continuous tx frame mode of the DW3000.
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_disablecontinuousframemode(dwchip_t *dw)
{
    // NOTE: dwt_configure, dwt_configuretxrf and dwt_configcontinuousframemode must be called before a call to this API
    dwt_dw3000_stop_repeated_frames(dw);
    dwt_dw3000_force_clocks(dw, FORCE_CLK_AUTO);
    dwt_dw3000_disable_rf_tx(dw, 1);
    dwt_dw3000_disable_rftx_blocks(dw);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function reads the raw battery voltage and temperature values of the DW IC.
 * The values read here will be the current values sampled by DW IC AtoD converters.
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters
 *
 * returns  (temp_raw<<8)|(vbat_raw)
 */
static uint16_t dwt_dw3000_readtempvbat(dwchip_t *dw)
{
    uint8_t vbat_raw = 0;
    uint8_t temp_raw = 0;
    uint8_t ldo_ctrl;
    uint16_t wr_buf;

    /* Enable MS2 LDO - this is needed to read SAR if device is in IDLE_RC state, this LDO is on in IDLE_PLL state */
    ldo_ctrl = dwt_read8bitoffsetreg(dw, LDO_CTRL_ID, 0);
    dwt_or8bitoffsetreg(dw, LDO_CTRL_ID, 0, LDO_CTRL_LDO_VDDMS2_EN_BIT_MASK);

    /*
     * SAR can read Vbat correctly by default. However, in order to read the Tsense value,
     * the appropriate bit must be set in the SAR_TEST register.
     */

    // Enable the TSENSE
    dwt_write8bitoffsetreg(dw, SAR_TEST_ID, 0, SAR_TEST_SAR_RDEN_BIT_MASK);

    // Reading All SAR inputs
    dwt_write8bitoffsetreg(dw, SAR_CTRL_ID, SAR_CTRL_SAR_START_BIT_OFFSET, SAR_CTRL_SAR_START_BIT_MASK);

    // Wait until SAR conversion is complete.
    while (!(dwt_read8bitoffsetreg(dw, SAR_STATUS_ID, SAR_STATUS_SAR_DONE_BIT_OFFSET) & SAR_STATUS_SAR_DONE_BIT_MASK))
        ;

    // Read voltage and temperature.
    wr_buf = dwt_read16bitoffsetreg(dw, SAR_READING_ID, SAR_READING_SAR_READING_VBAT_BIT_OFFSET);

    vbat_raw = (uint8_t)(wr_buf & 0x00ff);
    temp_raw = (uint8_t)(wr_buf >> 8);

    // Clear SAR enable
    dwt_write8bitoffsetreg(dw, SAR_CTRL_ID, SAR_CTRL_SAR_START_BIT_OFFSET, 0x00);

    // Disable the TSENSE
    dwt_write8bitoffsetreg(dw, SAR_TEST_ID, 0, 0x0 << SAR_TEST_SAR_RDEN_BIT_OFFSET);

    // restore LDO control register
    dwt_write8bitoffsetreg(dw, LDO_CTRL_ID, 0, ldo_ctrl);

    return (uint16_t)((temp_raw << 8) | (vbat_raw));
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief  this function takes in a raw temperature value and applies the conversion factor
 * to give true temperature. The dwt_initialise needs to be called before call to this to
 * ensure LOCAL_DATA(dw)->tempP contains the SAR_LTEMP value from OTP.
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param raw_temp - this is the 8-bit raw temperature value as read by dwt_dw3000_readtempvbat
 *
 * output parameters:
 *
 * returns: temperature sensor value
 */
static float dwt_dw3000_convertrawtemperature(dwchip_t *dw, uint8_t raw_temp)
{
    float realtemp;

    // the User Manual formula is: Temperature (�C) = ( (SAR_LTEMP - OTP_READ(Vtemp @ 22�C) ) x 1.05)        // Vtemp @ 22�C
    realtemp = (float)((raw_temp - LOCAL_DATA(dw)->tempP) * 1.05f) + 22.0f;
    return realtemp;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function takes in a raw voltage value and applies the conversion factor
 * to give true voltage. The dwt_initialise needs to be called before call to this to
 * ensure LOCAL_DATA(dw)->vBatP contains the SAR_LVBAT value from OTP
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param raw_voltage - this is the 8-bit raw voltage value as read by dwt_dw3000_readtempvbat
 *
 * output parameters:
 *
 * returns: voltage sensor value
 */
static float dwt_dw3000_convertrawvoltage(dwchip_t *dw, uint8_t raw_voltage)
{
    float realvolt;

    // Bench measurements gives approximately: VDDBAT = sar_read * Vref / max_code * 16x_atten   - assume Vref @ 3.0V
    realvolt = (float)((float)(raw_voltage - LOCAL_DATA(dw)->vBatP) * 0.4f * 16 / 255) + 3.0f;
    // realvolt = ((float)raw_voltage * 0.4f / 255) * 16;
    return realvolt;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function reads the temperature of the DW3000 that was sampled
 * on waking from Sleep/Deepsleep. They are not current values, but read on last
 * wakeup if DWT_RUNSAR bit is set in mode parameter of dwt_configuresleep
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters:
 *
 * returns: 8-bit raw temperature sensor value
 */
static uint8_t dwt_dw3000_readwakeuptemp(dwchip_t *dw)
{
    return dwt_read8bitoffsetreg(dw, SAR_READING_ID, 1);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function reads the battery voltage of the DW3000 that was sampled
 * on waking from Sleep/Deepsleep. They are not current values, but read on last
 * wakeup if DWT_RUNSAR bit is set in mode parameter of dwt_configuresleep
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters:
 *
 * returns: 8-bit raw battery voltage sensor value
 */
static uint8_t dwt_dw3000_readwakeupvbat(dwchip_t *dw)
{
    return dwt_read8bitoffsetreg(dw, SAR_READING_ID, 0);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function determines the adjusted bandwidth setting (PG_DELAY bitfield setting)
 * of the DW3000. The adjustment is a result of DW3000 internal PG cal routine, given a target count value it will try to
 * find the PG delay which gives the closest count value.
 * Manual sequencing of TX blocks and TX clocks need to be enabled for either channel 5 or 9.
 * This function presumes that the PLL is already in the IDLE state. Please configure the PLL to IDLE
 * state before calling this function, by calling dwt_configure.
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param target_count - uint16_t - the PG count target to reach in order to correct the bandwidth
 *
 * output parameters:
 * returns: (uint8_t) The setting that was written to the PG_DELAY register (when calibration completed)
 */
static uint8_t dwt_dw3000_calcbandwidthadj(dwchip_t *dw, uint16_t target_count)
{
    // Force system clock to FOSC/4 and TX clocks on and enable RF blocks
    dwt_dw3000_force_clocks(dw, FORCE_CLK_SYS_TX);
    dwt_dw3000_enable_rf_tx(dw, 0);
    dwt_dw3000_enable_rftx_blocks(dw);

    // Write to the PG target before kicking off PG auto-cal with given target value
    dwt_write16bitoffsetreg(dw, PG_CAL_TARGET_ID, 0x0, target_count & PG_CAL_TARGET_TARGET_BIT_MASK);
    // Run PG count cal
    dwt_or8bitoffsetreg(dw, PGC_CTRL_ID, 0x0, (uint8_t)(PGC_CTRL_PGC_START_BIT_MASK | PGC_CTRL_PGC_AUTO_CAL_BIT_MASK));
    // Wait for calibration to complete
    while (dwt_read8bitoffsetreg(dw, PGC_CTRL_ID, 0) & PGC_CTRL_PGC_START_BIT_MASK)
        ;

    // Restore clocks to AUTO and turn off TX blocks
    dwt_dw3000_disable_rftx_blocks(dw);
    dwt_dw3000_disable_rf_tx(dw, 0);
    dwt_dw3000_force_clocks(dw, FORCE_CLK_AUTO);

    return (dwt_read8bitoffsetreg(dw, TX_CTRL_HI_ID, 0) & TX_CTRL_HI_TX_PG_DELAY_BIT_MASK);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this function calculates the value in the pulse generator counter register (PGC_STATUS) for a given PG_DELAY
 * This is used to take a reference measurement, and the value recorded as the reference is used to adjust the
 * bandwidth of the device when the temperature changes. This function presumes that the PLL is already in the IDLE
 * state.
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param pgdly - uint8_t - the PG_DELAY (max value 63) to set (to control bandwidth), and to find the corresponding count value for
 *
 * output parameters:
 * returns (uint16_t) - The count value calculated from the provided PG_DELAY value (from PGC_STATUS) - used as reference
 * for later bandwidth adjustments
 */
static uint16_t dwt_dw3000_calcpgcount(dwchip_t *dw, uint8_t pgdly)
{
    uint16_t count = 0;

    // Force system clock to FOSC/4 and TX clocks on
    dwt_dw3000_force_clocks(dw, FORCE_CLK_SYS_TX);
    dwt_dw3000_enable_rf_tx(dw, 0);
    dwt_dw3000_enable_rftx_blocks(dw);

    dwt_write8bitoffsetreg(dw, TX_CTRL_HI_ID, TX_CTRL_HI_TX_PG_DELAY_BIT_OFFSET, pgdly & TX_CTRL_HI_TX_PG_DELAY_BIT_MASK);

    // Run count cal
    dwt_or8bitoffsetreg(dw, PGC_CTRL_ID, 0x0, PGC_CTRL_PGC_START_BIT_MASK);
    // Wait for calibration to complete
    while (dwt_read8bitoffsetreg(dw, PGC_CTRL_ID, 0) & PGC_CTRL_PGC_START_BIT_MASK)
        ;
    count = dwt_read16bitoffsetreg(dw, PGC_STATUS_ID, PGC_STATUS_PG_DELAY_COUNT_BIT_OFFSET) & PGC_STATUS_PG_DELAY_COUNT_BIT_MASK;

    dwt_dw3000_disable_rftx_blocks(dw);
    dwt_dw3000_disable_rf_tx(dw, 0);
    dwt_dw3000_force_clocks(dw, FORCE_CLK_AUTO);

    return count;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief
 * This function will re-calibrate and re-lock the PLL. If the cal/lock is successful DWT_SUCCESS
 * will be returned otherwise DWT_ERROR will be returned
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 *
 * output parameters:
 * returns DWT_SUCCESS for success or DWT_ERROR for error.
 */
static int dwt_dw3000_pll_cal(dwchip_t *dw)
{
    uint8_t flag, cnt;

    dwt_dw3000_setdwstate(dw, DWT_DW_IDLE_RC);
    dwt_dw3000_setdwstate(dw, DWT_DW_IDLE);

    for (flag = 1, cnt = 0; cnt < MAX_RETRIES_FOR_PLL; cnt++)
    {
        deca_usleep(DELAY_20uUSec);
        if (dwt_read8bitoffsetreg(dw, SYS_STATUS_ID, 0) & SYS_STATUS_CP_LOCK_BIT_MASK)
        { // PLL is locked
            flag = 0;
            break;
        }
    }
    if (flag)
    {
        return DWT_ERROR;
    }
    return DWT_SUCCESS;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function is used to control what rf port to use for TX/RX.
 *
 * input parameters:
 * @param dw - DW3xxx chip descriptor handler.
 * @param rfPort - enum value for selecting desired port
 * @param enable - enum value for enabling or disabling manual control of antenna selction
 *
 * No return value
 */
static void dwt_dw3000_configure_rf_port(dwchip_t *dw, dwt_rf_port_selection_e rfPort, dwt_rf_port_ctrl_e enable)
{
    uint32_t set_bits_val = 0;
    if (enable)
    {//Need to enable - set these bits + protect wrong rf_port value
        set_bits_val |= (((uint32_t)(rfPort) << RF_SWITCH_CTRL_ANTSWCTRL_BIT_OFFSET) & RF_SWITCH_CTRL_ANTSWCTRL_BIT_MASK);
        set_bits_val |= RF_SWITCH_CTRL_ANTSWEN_BIT_MASK;
    }
    dwt_modify32bitoffsetreg(dw, RF_SWITCH_CTRL_ID, 0, ~RF_SWITCH_CTRL_ANTSWCTRL_BIT_MASK, set_bits_val);
}

/* AES block */

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief   This function provides the API for the configuration of the AES block before first usage.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param pCfg    - pointer to the configuration structure, which contains the AES configuration data.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_configure_aes(dwchip_t *dw, const dwt_aes_config_t *pCfg)
{
    uint16_t tmp;

    tmp = pCfg->mode;
    tmp |= ((uint32_t)pCfg->key_size) << AES_CFG_KEY_SIZE_BIT_OFFSET;
    tmp |= ((uint32_t)pCfg->key_addr) << AES_CFG_KEY_ADDR_BIT_OFFSET;
    tmp |= ((uint32_t)pCfg->key_load) << AES_CFG_KEY_LOAD_BIT_OFFSET;
    tmp |= ((uint32_t)pCfg->key_src) << AES_CFG_KEY_SRC_BIT_OFFSET;
    tmp |= ((uint32_t)pCfg->mic) << AES_CFG_TAG_SIZE_BIT_OFFSET;
    tmp |= ((uint32_t)pCfg->aes_core_type) << AES_CFG_CORE_SEL_BIT_OFFSET;
    tmp |= ((uint32_t)pCfg->aes_key_otp_type) << AES_CFG_KEY_OTP_BIT_OFFSET;

    dwt_write16bitoffsetreg(dw, AES_CFG_ID, 0, tmp);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief   This gets mic size in bytes and convert it to value to write in AES_CFG
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param mic_size_in_bytes - mic size in bytes.
 *
 * @Return  dwt_mic_size_e - reg value number
 */
static dwt_mic_size_e dwt_dw3000_mic_size_from_bytes(dwchip_t *dw, uint8_t mic_size_in_bytes)
{
    (void)dw;
    dwt_mic_size_e mic_size = MIC_0;

    if (mic_size_in_bytes != 0)
    {
        mic_size = (dwt_mic_size_e)((mic_size_in_bytes >> 1) - 1);
    }
    return mic_size;
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief   This function provides the API for the configuration of the AES key before first usage.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param   *key - pointer to the key which will be programmed to the Key register
 *          Note, key register supports only 128-bit keys.
 *
 * output parameters
 *
 * no return value
 */
static void dwt_dw3000_set_keyreg_128(dwchip_t *dw, const dwt_aes_key_t *key)
{
    /* program Key to the register : only 128 bit key can be used */
    dwt_write32bitreg(dw, AES_KEY0_ID, (uint32_t)key->key0);
    dwt_write32bitreg(dw, AES_KEY1_ID, (uint32_t)key->key1);
    dwt_write32bitreg(dw, AES_KEY2_ID, (uint32_t)key->key2);
    dwt_write32bitreg(dw, AES_KEY3_ID, (uint32_t)key->key3);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief   poll AES block waiting for completion of encrypt/decrypt job
 *          It clears all received errors/statuses.
 *          This is not a safe function as it is waiting for AES_STS_AES_DONE_BIT_MASK forever.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * @return  AES_STS_ID status
 */
static uint8_t dwt_dw3000_wait_aes_poll(dwchip_t *dw)
{
    uint8_t tmp;
    do
    {
        tmp = dwt_read8bitoffsetreg(dw, AES_STS_ID, 0);
    } while (!(tmp & (AES_STS_AES_DONE_BIT_MASK | AES_STS_TRANS_ERR_BIT_MASK)));

    dwt_write8bitoffsetreg(dw, AES_STS_ID, 0, tmp); // clear all bits which were set as a result of AES operation

    return (tmp & 0x3F);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function update the core IV regs according to the core type
 *
 * DW3000 IC stores the nonce in AES_IV0_ID to AES_IV3_ID registers.
 * DW3000 IC, when operating in CCM* AES mode expects the nonce to be programmed into 4 words as follows:
 * AES_IV0_ID[0] = nonce[10]
 * AES_IV0_ID[1] = nonce[9]
 * AES_IV0_ID[2] = nonce[8]
 * AES_IV0_ID[3] = nonce[7]
 * AES_IV1_ID[0] = nonce[6]
 * AES_IV1_ID[1] = nonce[5]
 * AES_IV1_ID[2] = nonce[4]
 * AES_IV1_ID[3] = nonce[3]
 * AES_IV2_ID[0] = nonce[2]
 * AES_IV2_ID[1] = nonce[1]
 * AES_IV2_ID[2] = nonce[0]
 * AES_IV2_ID[3] = don't care
 * AES_IV3_ID[0] = payload_length[0]
 * AES_IV3_ID[1] = payload_length[1]
 * AES_IV3_ID[2] = nonce[12]
 * AES_IV3_ID[3] = nonce[11]
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param nonce - Pointer to the nonce
 * @param payload - Length of data payload to encrypt/decrypt
 *
 */
static void dwt_dw3000_update_nonce_CCM(dwchip_t *dw, uint8_t *nonce, uint16_t payload)
{
    uint8_t iv[16];
    iv[0] = nonce[10];
    iv[1] = nonce[9];
    iv[2] = nonce[8];
    iv[3] = nonce[7];
    iv[4] = nonce[6];
    iv[5] = nonce[5];
    iv[6] = nonce[4];
    iv[7] = nonce[3];
    iv[8] = nonce[2];
    iv[9] = nonce[1];
    iv[10] = nonce[0];
    iv[11] = 0x00; // don't care
    iv[12] = (uint8_t)payload;
    iv[13] = (uint8_t)(payload >> 8);
    iv[14] = nonce[12];
    iv[15] = nonce[11];

    dwt_writetodevice(dw, AES_IV0_ID, 0, 16, iv);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function update the nonce-IV regs when using GCM AES core type
 *
 * DW3000 IC, when operating in GCM AES mode expects the nonce to be programmed into 3 words as follows:
 * LSB (of nonce array) sent first. Nonce array is made up of 12 bytes.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param nonce - Pointer to the nonce value to set
 *
 */
static void dwt_dw3000_update_nonce_GCM(dwchip_t *dw, uint8_t *nonce)
{
    dwt_writetodevice(dw, AES_IV0_ID, 0, 12, nonce);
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
 * @param dw - DW3xxx chip descriptor handler.
 * @param job - pointer to AES job, contains data info and encryption info.
 * @param core_type - Core type
 *
 * @return  AES_STS_ID status bits
 */
static int8_t dwt_dw3000_do_aes(dwchip_t *dw, dwt_aes_job_t *job, dwt_aes_core_type_e core_type)
{
    uint32_t tmp, dest_reg;
    uint16_t allow_size;
    uint8_t ret;
    dwt_aes_src_port_e src_port;
    dwt_aes_dst_port_e dst_port;

    if (job->mic_size == MIC_ERROR)
    {
        return ERROR_WRONG_MIC_SIZE;
    }

    /* program Initialization Vector
     * */
    if (core_type == AES_core_type_GCM)
    {
        dwt_dw3000_update_nonce_GCM(dw, job->nonce);
    }
    else
    {
        dwt_dw3000_update_nonce_CCM(dw, job->nonce, job->payload_len);
    }

    /* write data to be encrypted.
     * for decryption data should be present in the src buffer
     * */
    tmp = job->header_len + job->payload_len;

    if (job->mode == AES_Encrypt)
    {
        if (job->src_port == AES_Src_Scratch)
        {
            allow_size = SCRATCH_BUFFER_MAX_LEN;
            dest_reg = SCRATCH_RAM_ID;
        }
        else
        {
            allow_size = TX_BUFFER_MAX_LEN;
            dest_reg = TX_BUFFER_ID;
        }
    }
    else if (job->mode == AES_Decrypt)
    {
        if (job->dst_port == AES_Dst_Scratch)
        {
            allow_size = SCRATCH_BUFFER_MAX_LEN;
        }
        else
        {
            allow_size = RX_BUFFER_MAX_LEN;
        }
    }
    else
    {
        return ERROR_WRONG_MODE;
    }

    if (tmp > (allow_size - job->mic_size - (unsigned int)FCS_LEN))
    {
        return ERROR_DATA_SIZE;
    }

    if (job->mode == AES_Encrypt)
    {
        dwt_writetodevice(dw, dest_reg, 0, job->header_len, job->header); /*!< non-encrypted header */
        dwt_writetodevice(dw, dest_reg, job->header_len, job->payload_len, job->payload); /*!< data to be encrypted */
    }

    /* Set SRC and DST ports in memory.
     * Current implementation uses frames started from start of the desired port
     * */
    src_port = job->src_port;
    if ((job->src_port == AES_Src_Rx_buf_0) || (job->src_port == AES_Src_Rx_buf_1))
    {
        if (LOCAL_DATA(dw)->dblbuffon == DBL_BUFF_ACCESS_BUFFER_1) // if the flag is 0x3 we are reading from RX_BUFFER_1
        {
            src_port = AES_Src_Rx_buf_1;
        }
        else
        {
            src_port = AES_Src_Rx_buf_0;
        }
    }

    dst_port = job->dst_port;
    if ((job->dst_port == AES_Dst_Rx_buf_0) || (job->dst_port == AES_Dst_Rx_buf_1))
    {
        if (LOCAL_DATA(dw)->dblbuffon == DBL_BUFF_ACCESS_BUFFER_1) // if the flag is 0x3 we are reading from RX_BUFFER_1
        {
            dst_port = AES_Dst_Rx_buf_1;
        }
        else
        {
            dst_port = AES_Dst_Rx_buf_0;
        }
    }
    else if (job->dst_port == AES_Dst_STS_key)
    {
        if (job->payload_len > STS_LEN_128BIT) // when writing to STS registers (destination port) payload cannot exceed 16 bytes
        {
            return ERROR_PAYLOAD_SIZE;
        }
    }

    tmp = (((uint32_t)src_port) << DMA_CFG0_SRC_PORT_BIT_OFFSET) | (((uint32_t)dst_port) << DMA_CFG0_DST_PORT_BIT_OFFSET);

    dwt_write32bitreg(dw, DMA_CFG0_ID, tmp);

    /* fill header length and payload length - the only known information of the frame.
     * Note, the payload length does not include MIC and FCS lengths.
     * So, if overall rx_frame length is 100 and header length is 10, MIC is 16 and FCS is 2,
     * then payload length is 100-10-16-2 = 72 bytes.
     * */
    tmp = (DMA_CFG1_HDR_SIZE_BIT_MASK & (((uint32_t)job->header_len) << DMA_CFG1_HDR_SIZE_BIT_OFFSET))
          | (DMA_CFG1_PYLD_SIZE_BIT_MASK & (((uint32_t)job->payload_len) << DMA_CFG1_PYLD_SIZE_BIT_OFFSET));

    dwt_write32bitreg(dw, DMA_CFG1_ID, tmp);

    /* start AES action encrypt/decrypt */
    dwt_write8bitoffsetreg(dw, AES_START_ID, 0, AES_START_AES_START_BIT_MASK);
    ret = dwt_dw3000_wait_aes_poll(dw);

    /* Read plain header and decrypted payload on correct AES decryption
     * and if instructed to do so, i.e. if job->mode == AES_Decrypt and
     * job->header or job->payload addresses are exist
     * */

    if (((ret & ~(AES_STS_RAM_EMPTY_BIT_MASK | AES_STS_RAM_FULL_BIT_MASK)) == AES_STS_AES_DONE_BIT_MASK) && (job->mode == AES_Decrypt))
    {
        uint32_t read_addr;

        if ((job->dst_port == AES_Dst_Rx_buf_0) || (job->dst_port == AES_Dst_Rx_buf_1))
        {
            if (LOCAL_DATA(dw)->dblbuffon == DBL_BUFF_ACCESS_BUFFER_1) // if the flag is 0x3 we are reading from RX_BUFFER_1
            {
                read_addr = RX_BUFFER_1_ID;
            }
            else
            {
                read_addr = RX_BUFFER_0_ID;
            }
        }
        else if (job->dst_port == AES_Dst_Tx_buf)
        {
            read_addr = TX_BUFFER_ID;
        }
        else
        {
            read_addr = SCRATCH_RAM_ID;
        }

        if (job->header != NULL)
        {
            if (job->header_len)
            {
                dwt_readfromdevice(dw, read_addr, 0, job->header_len, job->header);
            }
        }

        if (job->payload != NULL)
        {
            if (job->payload_len)
            {
                dwt_readfromdevice(dw, read_addr, job->header_len, job->payload_len, job->payload);
            }
        }
    }
    return (ret);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief   This function is used to write a 16 bit address to a desired Low-Energy device (LE) address. For frame pending to function when
 * the correct bits are set in the frame filtering configuration via the dwt_configureframefilter. See dwt_configureframefilter for more details.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param addr - the address value to be written to the selected LE register
 * @param leIndex - Low-Energy device (LE) address to write to
 *
 * no return value
 *
 */
static void dwt_dw3000_configure_le_address(dwchip_t *dw, uint16_t addr, int leIndex)
{
    switch (leIndex)
    {
    case 0:
        dwt_write16bitoffsetreg(dw, LE_PEND_01_ID, 0, addr);
        break;
    case 1:
        dwt_write16bitoffsetreg(dw, LE_PEND_01_ID, 2, addr);
        break;
    case 2:
        dwt_write16bitoffsetreg(dw, LE_PEND_23_ID, 0, addr);
        break;
    case 3:
        dwt_write16bitoffsetreg(dw, LE_PEND_23_ID, 2, addr);
        break;
    }
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function configures SFD type only: e.g. IEEE 4a - 8, DW-8, DW-16, or IEEE 4z -8 (binary)
 * The dwt_configure should be called prior to this to configure other parameters
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param sfdType    -   e.g. DWT_SFD_IEEE_4A, DWT_SFD_DW_8, DWT_SFD_DW_16, DWT_SFD_IEEE_4Z
 *
 * return none
 *
 */
static void dwt_dw3000_configuresfdtype(dwchip_t *dw, uint32_t sfdType)
{
    dwt_modify32bitoffsetreg(
        dw, CHAN_CTRL_ID, 0, (uint32_t)(~CHAN_CTRL_SFD_TYPE_BIT_MASK), (CHAN_CTRL_SFD_TYPE_BIT_MASK & (sfdType << CHAN_CTRL_SFD_TYPE_BIT_OFFSET)));
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function writes a value to the system status register (lower).
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param mask - mask value to send to the system status register (lower 32-bits).
 *               e.g. "SYS_STATUS_TXFRS_BIT_MASK" to clear the TX frame sent event.
 *
 * return none
 */
static void dwt_dw3000_writesysstatuslo(dwchip_t *dw, uint32_t mask)
{
    dwt_write32bitreg(dw, SYS_STATUS_ID, mask);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function writes a value to the system status register (higher).
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param mask - mask value to send to the system status register (higher 32-bits).
 *
 * return none
 */
static void dwt_dw3000_writesysstatushi(dwchip_t *dw, uint32_t mask)
{
    dwt_write16bitoffsetreg(dw, SYS_STATUS_HI_ID, 0, (uint16_t)mask);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function reads the current value of the system status register (lower 32 bits)
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * return A uint32_t value containing the value of the system status register (lower 32 bits)
 */
static uint32_t dwt_dw3000_readsysstatuslo(dwchip_t *dw)
{
    return dwt_read32bitoffsetreg(dw, SYS_STATUS_ID, 0);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function reads the current value of the system status register (higher 16 bits)
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * return A uint16_t value containing the value of the system status register (higher 16 bits)
 */
static uint16_t dwt_dw3000_readsysstatushi(dwchip_t *dw)
{
    /*
     * DW3000 SYS_STATUS_HI register is 13 bits wide, thus we revert to a 16-bit read of the register
     * instead of using a 32-bit read. Only DW3750 devices require a 32-bit write.
     */
    return dwt_read16bitoffsetreg(dw, SYS_STATUS_HI_ID, 0);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function writes a value to the Receiver Double Buffer status register.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 * @param mask - mask value to send to the register.
 *               e.g. "RDB_STATUS_CLEAR_BUFF0_EVENTS" to clear the clear buffer 0 events.
 *
 * return none
 */
static void dwt_dw3000_writerdbstatus(dwchip_t *dw, uint8_t mask)
{
    dwt_write8bitoffsetreg(dw, RDB_STATUS_ID, 0, mask);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function reads the current value of the Receiver Double Buffer status register.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * return A uint8_t value containing the value of the Receiver Double Buffer status register.
 */
static uint8_t dwt_dw3000_readrdbstatus(dwchip_t *dw)
{
    return dwt_read8bitoffsetreg(dw, SYS_STATUS_ID, 0);
}

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief This function will read the frame length of the last received frame.
 *        This function presumes that a good frame or packet has been received.
 *
 * input parameters
 * @param dw - DW3xxx chip descriptor handler.
 *
 * return frame_len - A uint16_t with the number of octets in the received frame.
 */
static uint16_t dwt_dw3000_getframelength(dwchip_t *dw)
{
    uint16_t finfo16;

    // Read frame info - Only the first two bytes of the register are used here.
    switch (LOCAL_DATA(dw)->dblbuffon)
    // check if in double buffer mode and if so which buffer host is currently accessing
    {
    case DBL_BUFF_ACCESS_BUFFER_1: // accessing frame info relating to the second buffer (RX_BUFFER_1)
        dwt_write8bitoffsetreg(dw, RDB_STATUS_ID, 0, DWT_RDB_STATUS_CLEAR_BUFF1_EVENTS); // clear DB status register bits corresponding to RX_BUFFER_1
        finfo16 = dwt_read16bitoffsetreg(dw, INDIRECT_POINTER_B_ID, 0);
        break;
    case DBL_BUFF_ACCESS_BUFFER_0: // accessing frame info relating to the first buffer (RX_BUFFER_0)
        dwt_write8bitoffsetreg(dw, RDB_STATUS_ID, 0, DWT_RDB_STATUS_CLEAR_BUFF0_EVENTS); // clear DB status register bits corresponding to RX_BUFFER_0
        finfo16 = dwt_read16bitoffsetreg(dw, BUF0_RX_FINFO, 0);
        break;
    default: // accessing frame info relating to the second buffer (RX_BUFFER_0) (single buffer mode)
        finfo16 = dwt_read16bitoffsetreg(dw, RX_FINFO_ID, 0);
        break;
    }

    // Report frame length - Standard frame length up to 127, extended frame length up to 1023 bytes
    if (LOCAL_DATA(dw)->longFrames == 0)
    {
        finfo16 &= RX_FINFO_STD_RXFLEN_MASK;
        LOCAL_DATA(dw)->cbData.datalength = finfo16;
    }
    else
    {
        finfo16 &= RX_FINFO_RXFLEN_BIT_MASK;
        LOCAL_DATA(dw)->cbData.datalength = finfo16;
    }

    return finfo16;
}


/*! ------------------------------------------------------------------------------------------------------------------
 *
 * Driver version 5.0.0
 *
 */

/*! ------------------------------------------------------------------------------------------------------------------
 * @brief this a chip-specific implementation of ioctl()
 *
 * */
static int dwt_ioctl(dwchip_t *dw, dwt_ioctl_e fn, int parm, void *ptr)
{
//    __set_PRIMASK(1);
    int ret = DWT_SUCCESS;

    switch (fn)
    {
    case DWT_WAKEUP:
        dwt_dw3000_wakeup_ic(dw);
        break;

    case DWT_FORCETRXOFF:
        dwt_dw3000_forcetrxoff(dw);
        break;

    case DWT_STARTTX:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            ret = dwt_dw3000_starttx(dw, *tmp, NULL);
        }
        break;

    case DWT_STARTTX_WITH_STATUS:
        ret = dwt_dw3000_starttx(dw, (uint8_t)parm, (dwt_tx_start_status_t *)ptr);
        break;

    case DWT_SETDELAYEDTRXTIME:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            dwt_dw3000_setdelayedtrxtime(dw, *tmp);
        }
        break;

    case DWT_SETKEYREG128:
        dwt_dw3000_set_keyreg_128(dw, (const dwt_aes_key_t *)ptr);
        break;

    case DWT_CONFIGURELEADDRESS:
        if (ptr)
        {
            struct dwt_configure_le_address_s *tmp = (struct dwt_configure_le_address_s *)ptr;
            dwt_dw3000_configure_le_address(dw, tmp->addr, tmp->leIndex);
        }
        break;

    case DWT_CONFIGURESFDTYPE:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            dwt_dw3000_configuresfdtype(dw, *tmp);
        }
        break;

    case DWT_ENABLEGPIOCLOCKS:
        dwt_dw3000_enablegpioclocks(dw);
        break;

    case DWT_OTPREVISION:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            *tmp = dwt_dw3000_otprevision(dw);
        }
        break;

    case DWT_GETICREFVOLT:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            *tmp = dwt_dw3000_geticrefvolt(dw);
        }
        break;

    case DWT_GETICREFTEMP:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            *tmp = dwt_dw3000_geticreftemp(dw);
        }
        break;

    case DWT_GETPARTID:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            *tmp = dwt_dw3000_getpartid(dw);
        }
        break;

    case DWT_GETLOTID:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            *tmp = dwt_dw3000_getlotid(dw);
        }
        break;

    case DWT_SIGNALRXBUFFFREE:
        dwt_dw3000_signal_rx_buff_free(dw);
        break;

    case DWT_SETRXAFTERTXDELAY:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            dwt_dw3000_setrxaftertxdelay(dw, *tmp);
        }
        break;

    case DWT_ENABLESPICRCCHECK:
        if (ptr)
        {
            struct dwt_enable_spi_crc_check_s *tmp = (struct dwt_enable_spi_crc_check_s *)ptr;
            dwt_dw3000_enablespicrccheck(dw, tmp->crc_mode, tmp->spireaderr_cb);
        }
        break;

    case DWT_ENABLEAUTOACK:
        if (ptr)
        {
            struct dwt_enable_auto_ack_s *tmp = (struct dwt_enable_auto_ack_s *)ptr;
            dwt_dw3000_enableautoack(dw, tmp->responseDelayTime, tmp->enable);
        }
        break;

    case DWT_CHECKDEVID:
        ret = dwt_dw3000_check_dev_id(dw);
        break;

    case DWT_CONFIGCIADIAG:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            dwt_dw3000_configciadiag(dw, *tmp);
        }
        break;

    case DWT_ENTERSLEEPAFTERTX:
        dwt_dw3000_entersleepaftertx(dw, parm);
        break;

    case DWT_SETFINEGRAINTXSEQ:
        dwt_dw3000_setfinegraintxseq(dw, parm);
        break;

    case DWT_SETLNAPAMODE:
        dwt_dw3000_setlnapamode(dw, parm);
        break;

    case DWT_READPGDELAY:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            *tmp = dwt_dw3000_readpgdelay(dw);
        }
        break;

    case DWT_CONFIGURESTSKEY:
        dwt_dw3000_configurestskey(dw, ptr);
        break;

    case DWT_CONFIGURESTSIV:
        dwt_dw3000_configurestsiv(dw, ptr);
        break;

    case DWT_CONFIGURESTSLOADIV:
        dwt_dw3000_configurestsloadiv(dw);
        break;

    case DWT_CONFIGMRXLUT:
        dwt_dw3000_configmrxlut(dw, parm);
        break;

    case DWT_RESTORECONFIG:
        dwt_dw3000_restoreconfig(dw);
        break;

    case DWT_CONFIGURESTSMODE:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            dwt_dw3000_configurestsmode(dw, *tmp);
        }
        break;

    case DWT_SETRXANTENNADELAY:
        if (ptr)
        {
            uint16_t *tmp = (uint16_t *)ptr;
            dwt_dw3000_setrxantennadelay(dw, *tmp);
        }
        break;

    case DWT_SETTXANTENNADELAY:
        if (ptr)
        {
            uint16_t *tmp = (uint16_t *)ptr;
            dwt_dw3000_settxantennadelay(dw, *tmp);
        }
        break;

    case DWT_READRXSCRATCHDATA:
        if (ptr)
        {
            struct dwt_rw_data_s *rd = (struct dwt_rw_data_s *)ptr;
            dwt_dw3000_read_rx_scratch_data(dw, rd->buffer, rd->length, rd->offset);
        }
        break;

    case DWT_READRXDATA:
        if (ptr)
        {
            struct dwt_rw_data_s *rd = (struct dwt_rw_data_s *)ptr;
            dwt_dw3000_readrxdata(dw, rd->buffer, rd->length, rd->offset);
        }
        break;

    case DWT_WRITETXDATA:
        if (ptr)
        {
            struct dwt_rw_data_s *wr = (struct dwt_rw_data_s *)ptr;
            dwt_dw3000_writetxdata(dw, wr->length, wr->buffer, wr->offset);
        }
        break;

    case DWT_WRITETXFCTRL:
        if (ptr)
        {
            struct dwt_tx_fctrl_s *txfctrl = (struct dwt_tx_fctrl_s *)ptr;
            dwt_dw3000_writetxfctrl(dw, txfctrl->txFrameLength, txfctrl->txBufferOffset, txfctrl->ranging);
        }
        break;

    case DWT_READCLOCKOFFSET:
        if (ptr)
        {
            int16_t *tmp = (int16_t *)ptr;
            *tmp = dwt_dw3000_readclockoffset(dw);
        }
        break;

    case DWT_READCARRIERINTEGRATOR:
        if (ptr)
        {
            int32_t *tmp = (int32_t *)ptr;
            *tmp = dwt_dw3000_readcarrierintegrator(dw);
        }
        break;

    case DWT_CLEARAONCONFIG:
        dwt_dw3000_clearaonconfig(dw);
        break;

    case DWT_CALCBANDWIDTHADJ:
        if (ptr)
        {
            struct dwt_calc_bandwidth_adj_s *tmp = (struct dwt_calc_bandwidth_adj_s *)ptr;
            tmp->result = dwt_dw3000_calcbandwidthadj(dw, tmp->target_count);
        }
        break;

    case DWT_READDIAGNOSTICS:
        dwt_dw3000_readdiagnostics(dw, (dwt_rxdiag_t *)ptr);
        break;

    case DWT_READTXTIMESTAMPHI32:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            *tmp = dwt_dw3000_readtxtimestamphi32(dw);
        }
        break;

    case DWT_READTXTIMESTAMPLO32:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            *tmp = dwt_dw3000_readtxtimestamplo32(dw);
        }
        break;

    case DWT_READTXTIMESTAMP:
        dwt_dw3000_readtxtimestamp(dw, (uint8_t *)ptr);
        break;

    case DWT_READPDOA:
        if (ptr)
        {
            int16_t *tmp = (int16_t *)ptr;
            *tmp = dwt_dw3000_readpdoa(dw);
        }
        break;

    case DWT_READTDOA:
        dwt_dw3000_readtdoa(dw, (uint8_t *)ptr);
        break;

    case DWT_READWAKEUPTEMP:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            *tmp = dwt_dw3000_readwakeuptemp(dw);
        }
        break;

    case DWT_READWAKEUPVBAT:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            *tmp = dwt_dw3000_readwakeupvbat(dw);
        }
        break;

    case DWT_OTPWRITEANDVERIFY:
        if (ptr)
        {
            struct dwt_opt_write_and_verify_s *tmp = (struct dwt_opt_write_and_verify_s *)ptr;
            ret = dwt_dw3000_otpwriteandverify(dw, tmp->value, tmp->address);
        }
        break;

    case DWT_ENTERSLEEP:
        dwt_dw3000_entersleep(dw, parm);
        break;

    case DWT_CONFIGURESLEEPCNT:
        if (ptr)
        {
            uint16_t *tmp = (uint16_t *)ptr;
            dwt_dw3000_configuresleepcnt(dw, *tmp);
        }
        break;

    case DWT_CALIBRATESLEEPCNT:
        if (ptr)
        {
            uint16_t *tmp = (uint16_t *)ptr;
            *tmp = dwt_dw3000_calibratesleepcnt(dw);
        }
        break;

    case DWT_CONFIGURESLEEP:
        if (ptr)
        {
            struct dwt_configure_sleep_s *tmp = (struct dwt_configure_sleep_s *)ptr;
            dwt_dw3000_configuresleep(dw, tmp->mode, tmp->wake);
        }
        break;

    case DWT_SOFTRESET:
        dwt_dw3000_softreset(dw);
        break;

    case DWT_SETXTALTRIM:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            dwt_dw3000_setxtaltrim(dw, *tmp);
        }
        break;

    case DWT_GETXTALTRIM:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            *tmp = dwt_dw3000_getxtaltrim(dw);
        }
        break;

    case DWT_CONFIGCWMODE:
        dwt_dw3000_configcwmode(dw);
        break;

    case DWT_REPEATEDCW:
        if (ptr)
        {
            struct dwt_repeated_cw_s *tmp = (struct dwt_repeated_cw_s *)ptr;
            dwt_dw3000_repeated_cw(dw, tmp->cw_enable, tmp->cw_mode_config);
        }
        break;

    case DWT_READTEMPVBAT:
        if (ptr)
        {
            uint16_t *tmp = (uint16_t *)ptr;
            *tmp = dwt_dw3000_readtempvbat(dw);
        }
        break;

    case DWT_CONVERTRAWTEMP:
        if (ptr)
        {
            struct dwt_convert_raw_temp_s *tmp = (struct dwt_convert_raw_temp_s *)ptr;
            tmp->result = dwt_dw3000_convertrawtemperature(dw, tmp->raw_temp);
        }
        break;

    case DWT_CONVERTRAWVBAT:
        if (ptr)
        {
            struct dwt_convert_raw_volt_s *tmp = (struct dwt_convert_raw_volt_s *)ptr;
            tmp->result = dwt_dw3000_convertrawvoltage(dw, tmp->raw_voltage);
        }
        break;

    case DWT_CONFIGCONTINUOUSFRAMEMODE:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            dwt_dw3000_configcontinuousframemode(dw, *tmp);
        }
        break;

    case DWT_DISABLECONTINUOUSFRAMEMODE:
        dwt_dw3000_disablecontinuousframemode(dw);
        break;

    case DWT_STOPREPEATEDFRAMES:
        dwt_dw3000_stop_repeated_frames(dw);
        break;

    case DWT_REPEATEDFRAMES:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            dwt_dw3000_repeated_frames(dw, *tmp);
        }
        break;

    case DWT_READSTSQUALITY:
        ret = dwt_dw3000_readstsquality(dw, (int16_t *)ptr);
        break;

    case DWT_DOAES:
        if (ptr)
        {
            struct dwt_do_aes_s *tmp = (struct dwt_do_aes_s *)ptr;
            tmp->result = dwt_dw3000_do_aes(dw, tmp->job, tmp->core_type);
        }
        break;

    case DWT_CONFIGUREAES:
        dwt_dw3000_configure_aes(dw, (const dwt_aes_config_t *)ptr);
        break;

    case DWT_MICSIZEFROMBYTES:
        if (ptr)
        {
            struct dwt_mic_size_from_bytes_s *tmp = (struct dwt_mic_size_from_bytes_s *)ptr;
            tmp->result = dwt_dw3000_mic_size_from_bytes(dw, tmp->mic_size_in_bytes);
        }
        break;

    case DWT_READEVENTCOUNTERS:
        dwt_dw3000_readeventcounters(dw, (dwt_deviceentcnts_t *)ptr);
        break;

    case DWT_CONFIGEVENTCOUNTERS:
        dwt_dw3000_configeventcounters(dw, parm);
        break;

    case DWT_SETPREAMBLEDETECTTIMEOUT:
        if (ptr)
        {
            uint16_t *tmp = (uint16_t *)ptr;
            dwt_dw3000_setpreambledetecttimeout(dw, *tmp);
        }
        break;

    case DWT_SETSNIFFMODE:
        if (ptr)
        {
            struct dwt_set_sniff_mode_s *tmp = (struct dwt_set_sniff_mode_s *)ptr;
            dwt_dw3000_setsniffmode(dw, tmp->enable, tmp->timeOn, tmp->timeOff);
        }
        break;

    case DWT_SETRXTIMEOUT:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            dwt_dw3000_setrxtimeout(dw, *tmp);
        }
        break;

    case DWT_AONREAD:
        if (ptr)
        {
            struct dwt_aon_read_s *tmp = (struct dwt_aon_read_s *)ptr;
            tmp->ret_val = dwt_dw3000_aon_read(dw, tmp->aon_address);
        }
        break;

    case DWT_AONWRITE:
        if (ptr)
        {
            struct dwt_aon_write_s *tmp = (struct dwt_aon_write_s *)ptr;
            dwt_dw3000_aon_write(dw, tmp->aon_address, tmp->aon_write_data);
        }
        break;

    case DWT_READSTSSTATUS:
        ret = dwt_dw3000_readstsstatus(dw, (uint16_t *)ptr, parm);
        break;

    case DWT_SETLEDS:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            dwt_dw3000_setleds(dw, *tmp);
        }
        break;

    case DWT_SETDWSTATE:
        dwt_dw3000_setdwstate(dw, parm);
        break;

    case DWT_READSYSTIME:
        dwt_dw3000_readsystime(dw, (uint8_t *)ptr);
        break;

    case DWT_CHECKIDLERC:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            *tmp = dwt_dw3000_checkidlerc(dw);
        }
        break;

    case DWT_CHECKIRQ:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            *tmp = dwt_dw3000_checkirq(dw);
        }
        break;

    case DWT_CONFIGUREFRAMEFILTER:
        if (ptr)
        {
            struct dwt_configure_ff_s *tmp = (struct dwt_configure_ff_s *)ptr;
            dwt_dw3000_configureframefilter(dw, tmp->enabletype, tmp->filtermode);
        }
        break;

    case DWT_SETEUI:
        dwt_dw3000_seteui(dw, (uint8_t *)ptr);
        break;

    case DWT_GETEUI:
        dwt_dw3000_geteui(dw, (uint8_t *)ptr);
        break;

    case DWT_SETPANID:
        if (ptr)
        {
            uint16_t *tmp = (uint16_t *)ptr;
            dwt_dw3000_setpanid(dw, *tmp);
        }
        break;

    case DWT_SETADDRESS16:
        if (ptr)
        {
            uint16_t *tmp = (uint16_t *)ptr;
            dwt_dw3000_setaddress16(dw, *tmp);
        }
        break;

    case DWT_READRXTIMESTAMP:
        dwt_dw3000_readrxtimestamp(dw, (uint8_t *)ptr);
        break;

    case DWT_READRXTIMESTAMP_IPATOV:
        dwt_dw3000_readrxtimestamp_ipatov(dw, (uint8_t *)ptr);
        break;

    case DWT_READRXTIMESTAMPUNADJ:
        dwt_dw3000_readrxtimestampunadj(dw, (uint8_t *)ptr);
        break;

    case DWT_READRXTIMESTAMPHI32:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            *tmp = dwt_dw3000_readrxtimestamphi32(dw);
        }
        break;

    case DWT_READRXTIMESTAMPLO32:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            *tmp = dwt_dw3000_readrxtimestamplo32(dw);
        }
        break;

    case DWT_READRXTIMESTAMP_STS:
        dwt_dw3000_readrxtimestamp_sts(dw, (uint8_t *)ptr);
        break;

    case DWT_READSYSTIMESTAMPHI32:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            *tmp = dwt_dw3000_readsystimehi32(dw);
        }
        break;

    case DWT_OTPREAD:
        if (ptr)
        {
            struct dwt_otp_read_s *d = (struct dwt_otp_read_s *)ptr;
            dwt_dw3000_otpread(dw, d->address, d->array, d->length);
        }
        break;

    case DWT_SETPLENFINE:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            dwt_dw3000_setplenfine(dw, *tmp);
        }
        break;

    case DWT_RUNPGFCAL:
        ret = dwt_dw3000_run_pgfcal(dw);
        break;

    case DWT_PGF_CAL:
        ret = dwt_dw3000_pgf_cal(dw, parm);
        break;

    case DWT_CALCPGCOUNT:
        if (ptr)
        {
            struct dwt_calc_pg_count_s *tmp = (struct dwt_calc_pg_count_s *)ptr;
            tmp->result = dwt_dw3000_calcpgcount(dw, tmp->pgdly);
        }
        break;

    case DWT_PLL_CAL:
        ret = dwt_dw3000_pll_cal(dw);
        break;

    case DWT_CONFIGURE_RF_PORT:
        if (ptr)
        {
            struct dwt_config_rf_port_s *tmp = (struct dwt_config_rf_port_s *)ptr;
            dwt_dw3000_configure_rf_port(dw, tmp->port, tmp->enable);
        }
        break;

    case DWT_SETGPIOMODE:
        if (ptr)
        {
            struct dwt_set_gpio_mode_s *tmp = (struct dwt_set_gpio_mode_s *)ptr;
            dwt_dw3000_setgpiomode(dw, tmp->mode, tmp->mask);
        }
        break;

    case DWT_SETGPIODIR:
        if (ptr)
        {
            uint16_t *tmp = (uint16_t *)ptr;
            dwt_dw3000_setgpiodir(dw, *tmp);
        }
        break;

    case DWT_SETGPIOVALUE:
        if (ptr)
        {
            uint16_t *tmp = (uint16_t *)ptr;
            dwt_dw3000_setgpiovalue(dw, *tmp);
        }
        break;

    case DWT_SETDBLRXBUFFMODE:
        if (ptr)
        {
            struct dwt_set_dbl_rx_buff_mode_s *tmp = (struct dwt_set_dbl_rx_buff_mode_s *)ptr;
            dwt_dw3000_setdblrxbuffmode(dw, tmp->dbl_buff_state, tmp->dbl_buff_mode);
        }
        break;

    case DWT_SETREFERENCETRXTIME:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            dwt_dw3000_setreferencetrxtime(dw, *tmp);
        }
        break;

    case DWT_READ_REG:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            *tmp = dwt_read32bitreg(dw, parm);
        }
        break;

    case DWT_WRITE_REG:
        dwt_write32bitreg(dw, parm, (uint32_t)ptr);
        break;

    case DWT_GETDGCDECISION:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            *tmp = dwt_dw3000_get_dgcdecision(dw);
        }
        break;

#ifdef WIN32
//    case DWT_SPICSWAKEUP:
//        if (ptr)
//        {
//            struct dwt_spi_cs_wakeup_s *tmp = (struct dwt_spi_cs_wakeup_s *)ptr;
//            ret = dwt_dw3000_spicswakeup(dw, tmp->buff, tmp->length);
//        }
//        break;
#endif // WIN32

    case DWT_WRITESYSSTATUSLO:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            dwt_dw3000_writesysstatuslo(dw, *tmp);
        }
        break;

    case DWT_WRITESYSSTATUSHI:
        if (ptr)
        {
            /*
             * DW3000 SYS_STATUS_HI register is 13 bits wide, thus we revert to a 16-bit write of the register
             * instead of using a 32-bit write. Only DW3750 devices require a 32-bit write.
             */
            uint32_t *tmp = (uint32_t *)ptr;
            dwt_dw3000_writesysstatushi(dw, (uint16_t)*tmp);
        }
        break;

    case DWT_READSYSSTATUSLO:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            *tmp = dwt_dw3000_readsysstatuslo(dw);
        }
        break;

    case DWT_READSYSSTATUSHI:
        if (ptr)
        {
            /*
             * DW3000 SYS_STATUS_HI register is 13 bits wide, thus we revert to a 16-bit read of the register
             * instead of using a 32-bit read. Only DW3750 devices require a 32-bit write.
             */
            uint32_t *tmp = (uint32_t *)ptr;
            *tmp = (uint32_t)dwt_dw3000_readsysstatushi(dw);
        }
        break;

    case DWT_WRITERDBSTATUS:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            dwt_dw3000_writerdbstatus(dw, *tmp);
        }
        break;

    case DWT_READRDBSTATUS:
        if (ptr)
        {
            uint8_t *tmp = (uint8_t *)ptr;
            *tmp = dwt_dw3000_readrdbstatus(dw);
        }
        break;

    case DWT_GETFRAMELENGTH:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            *tmp = dwt_dw3000_getframelength(dw);
        }
        break;

    case DWT_READGPIOVALUE:
        if (ptr)
        {
            uint16_t *tmp = (uint16_t *)ptr;
            *tmp = dwt_dw3000_readgpiovalue(dw);
        }
        break;
        
    case DWT_READPDOAOFFSET:
        if (ptr)
        {
            uint32_t *tmp = (uint32_t *)ptr;
            *tmp = dwt_read32bitreg(dw, CIA_ADJUST_ID);
        }
        break;
        
    case DWT_SETPDOAOFFSET:
        if (ptr)
        {
            uint16_t tmp = *((uint16_t *)ptr);
            tmp &= ~CIA_ADJUST_PDOA_ADJ_OFFSET_BIT_MASK; 
            dwt_modify16bitoffsetreg(dw, CIA_ADJUST_ID, 0, (uint16_t)~CIA_ADJUST_PDOA_ADJ_OFFSET_BIT_MASK, tmp);
        }
        break;
        
    default:
        ret = -1; //_Err_not_supported;
        break;
    }
//    __set_PRIMASK(0);
    return (ret);
}

/* Non-STD interface fn() */
//static int _init(struct dwchip_s *dw)
//{
//    int ret = dwt_dw3000_initialise(dw, dw->config->mode);
//    dw->SPI->set_dw_spi_fast_rate();
//    uint32_t dev_id;
//#define DW3XXX_DEVICE_ID 0
//    dwt_ioctl(dw, DWT_READ_REG, DW3XXX_DEVICE_ID, (void *)&dev_id);

//    dwt_dw3000_configure(dw, dw->config->rxtx_config->pdwCfg);
//    dwt_dw3000_configuretxrf(dw, dw->config->rxtx_config->txConfig);

//    /* set antenna delays */
//    dwt_dw3000_setrxantennadelay(dw, dw->config->rxtx_config->rxAntDelay);
//    dwt_dw3000_settxantennadelay(dw, dw->config->rxtx_config->txAntDelay);

//    dwt_dw3000_setrxaftertxdelay(dw, 0); /**< no any delays set by default : part of config of receiver on Tx sending */
//    dwt_dw3000_setrxtimeout(dw, 0); /**< no any delays set by default : part of config of receiver on Tx sending */

//    dwt_dw3000_configureframefilter(dw, dw->config->rxtx_config->frameFilter, dw->config->rxtx_config->frameFilterMode);

//    dwt_dw3000_setpanid(dw, dw->config->rxtx_config->panId);

//    dwt_dw3000_setaddress16(dw, dw->config->rxtx_config->shortadd);

//    return ret;
//}

//static void _deinit(struct dwchip_s *p)
//{
//    (void)p;
//    return;
//}

//_prs: this fn() are for compatibility with MCPS: could migrate to the interface
static int prs_sys_status_and_or(struct dwchip_s *dw, uint32_t _and, uint32_t _or)
{
    dwt_modify32bitoffsetreg(dw, SYS_STATUS_ID, 0, _and, _or);
    return 0;
}

static void prs_ack_enable(struct dwchip_s *dw, int en)
{
    dwt_modify8bitoffsetreg(dw, SYS_CFG_ID, 1, (en) ? (~(SYS_CFG_AUTO_ACK_BIT_MASK >> 8)) : (0xFF), (en) ? (SYS_CFG_AUTO_ACK_BIT_MASK >> 8) : (0));
    return;
}

/* chip-specific operation structure with chip-specific ioctl() */
const struct dwt_ops_s dw3000_ops = {
#ifndef WIN32
    // .init = _init,
    // .deinit = _deinit,
    // .tx_frame = interface_tx_frame,
    // .rx_enable = interface_rx_enable,
    // .rx_disable = interface_rx_disable,
    // .get_timestamp = interface_get_timestamp,
    // .get_rx_frame = interface_get_rx_frame,
    // .set_hrp_uwb_params = NULL,
    // .set_channel = NULL,
    // .set_hw_addr_filt = NULL,
#endif //WIN32
    // interface fn() here
    .compat = {
        .configure = dwt_dw3000_configure,
        .write_tx_data = dwt_dw3000_writetxdata,
        .write_tx_fctrl = dwt_dw3000_writetxfctrl,
        .read_rx_data = dwt_dw3000_readrxdata,
        .read_acc_data = dwt_dw3000_readaccdata,
        .read_rx_timestamp = dwt_dw3000_readrxtimestamp,
        .configure_tx_rf = dwt_dw3000_configuretxrf,
        .set_interrupt = dwt_dw3000_setinterrupt,
        .rx_enable = dwt_dw3000_rxenable,
        .initialize = dwt_dw3000_initialise,
        .xfer = dwt_xfer3000,
    },
    //ioctl()
    .ioctl = dwt_ioctl, //chip-specific

    .mcps_compat = {
        .sys_status_and_or = prs_sys_status_and_or,
        .ack_enable = prs_ack_enable,
        .set_interrupt = dwt_dw3000_setinterrupt
    },

    .isr = dwt_dw3000_isr,
};

/* DW3000 Driver descriptor */
#ifdef WIN32
//#pragma section(".dwt$c") // Specific entry for DW3000 structure
//__declspec(allocate(".dwt$c")) const struct dwt_driver_s dw3000_driver = {
#else
const struct dwt_driver_s dw3000_driver /*__attribute__((section(".dw_drivers")))*/ = {
#endif //WIN32
    .devid = (uint32_t)DWT_DW3000_PDOA_DEV_ID,
    .devmatch = 0xffffff0f,
    .name = "DW3000",
    .version = "DW3000 Device Driver Version 05.01.00",
    .dwt_ops = &dw3000_ops,
    .vernum = 0x050100 };

/* Undefining local macros */
#undef LOCAL_DATA

#undef LDOTUNELO_ADDRESS
#undef LDOTUNEHI_ADDRESS
#undef PARTID_ADDRESS
#undef LOTID_ADDRESS
#undef VBAT_ADDRESS
#undef VTEMP_ADDRESS
#undef XTRIM_ADDRESS
#undef OTPREV_ADDRESS
#undef BIAS_TUNE_ADDRESS
#undef DGC_TUNE_ADDRESS
#undef B20_SIGN_EXTEND_TEST
#undef B20_SIGN_EXTEND_MASK
#undef DRX_CARRIER_INT_LEN
#undef CIA_MANUALLOWERBOUND_TH_64
#undef STSQUAL_THRESH_64
#undef BIT12_SIGN_SHIFT
#undef B12_SIGN_EXTEND_TEST
#undef B12_SIGN_EXTEND_MASK

#undef dwt_write32bitreg
#undef dwt_read32bitreg
#undef dwt_writefastCMD
#undef dwt_or8bitoffsetreg
#undef dwt_and8bitoffsetreg
#undef dwt_and_or8bitoffsetreg
#undef dwt_set_bit_num_8bit_reg
#undef dwt_clr_bit_num_8bit_reg
#undef dwt_or16bitoffsetreg
#undef dwt_and16bitoffsetreg
#undef dwt_and_or16bitoffsetreg
#undef dwt_set_bit_num_16bit_reg
#undef dwt_clr_bit_num_16bit_reg
#undef dwt_or32bitoffsetreg
#undef dwt_and32bitoffsetreg
#undef dwt_and_or32bitoffsetreg
#undef dwt_set_bit_num_32bit_reg
#undef dwt_clr_bit_num_32bit_reg
/* ===============================================================================================
   List of expected (known) device ID handled by this software
   ===============================================================================================

 as defined in the deca_device_api.h

   ===============================================================================================
*/
