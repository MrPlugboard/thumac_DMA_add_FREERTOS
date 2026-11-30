#include "twi_user.h"
#include "drv_hrt.h"
#include "si117x_config.h"
#include "ms5837.h"
#include <string.h>
static const nrf_drv_twi_t m_twi_master = NRF_DRV_TWI_INSTANCE(0);

#ifdef OHRLIB_PRESENT	
#include "Ohrdriver.h"
#endif

uint8_t sda_hrs = 9,scl_hrs = 8;
#define  TWI_DELAY_HRS() nrf_delay_us(100)
#define  IIC_DELAY(A)    nrf_delay_us((A)*100)

static bool twi_master_clear_bus(void);
static bool twi_master_issue_startcondition(void);
static bool twi_master_issue_stopcondition(void);
static bool twi_master_clock_byte(uint_fast8_t databyte);
static bool twi_master_clock_byte_in(uint8_t * databyte, bool ack);
static bool twi_master_wait_while_scl_low(void);

/**
 * @brief TWI events handler.
 */
static volatile bool twi0_xfer_done = false;
void twi_handler(nrf_drv_twi_evt_t const * p_event, void * p_context)
{
    switch (p_event->type)
    {
        case NRF_DRV_TWI_EVT_DONE:
            twi0_xfer_done = true;
            break;
        default:
            break;
    }
}

static ret_code_t twi_master_init(u8 clear_bus_init_t)
{
    ret_code_t ret;
	uint8_t reg =0, pata;
	if(clear_bus_init_t)
	{
//		static u8 reintTime = 0;
//		if(!reintTime)
//		{		
//			u8 strlog[30]={0};
//			sprintf(strlog, "reinit twi\r\n"); //记录重新初始化次数
//			write_log_tack((u32 *)strlog, strlen(strlog));
//			reintTime = 1;
//		}
		hrs_iic_init(TWI_SDA_M,TWI_SCL_M);
		nrfx_twim_uninit(&m_twi_master.u.twim);
	}
		
    const nrf_drv_twi_config_t config =
    {
       .scl                = TWI_SCL_M,
       .sda                = TWI_SDA_M,
       .frequency          = (nrf_drv_twi_frequency_t)NRF_TWI_FREQ_250K,
       .interrupt_priority = APP_IRQ_PRIORITY_HIGH,
       .clear_bus_init     = clear_bus_init_t
    };

//    ret = nrf_drv_twi_init(&m_twi_master, &config, NULL, NULL);
	ret = nrf_drv_twi_init(&m_twi_master, &config, twi_handler, NULL);
	APP_ERROR_CHECK(ret);
	nrf_drv_twi_enable(&m_twi_master);
    return ret;
}
/*
	I2C挂载的设备：
	NFC:400Kz
	si1181:400KHz
	ms5837:400KHz
	qmc5883l:400Kz
*/
void twi_config(void)
{
	twi_master_init(0);
}


char i2cChecFlag = 1;
void drv_i2c_read(uint8_t dev_address, uint8_t reg_address, uint8_t * data, uint16_t length)
{
	ret_code_t ret;
	twi0_xfer_done = false;
	ret = nrf_drv_twi_tx(&m_twi_master, dev_address, &reg_address, 1, true);
//	APP_ERROR_CHECK(ret);
	u16 waitTime25us = 0; //250Kbps 1byte估算40us
	while (twi0_xfer_done == false && (waitTime25us++) < (2+8))
		nrf_delay_us(40);
	twi0_xfer_done = false;
	if(ret == NRF_SUCCESS)ret = nrf_drv_twi_rx(&m_twi_master, dev_address, data, length);
//	APP_ERROR_CHECK(ret);
	waitTime25us = 0; //250Kbps 1byte估算40us
	while (twi0_xfer_done == false && (waitTime25us++) < (length+2+8))
		nrf_delay_us(40);
	twi0_xfer_done = false;
	
	if(ret != NRF_SUCCESS)
		twi_master_init(1);
	
}

void drv_i2c_write(uint8_t dev_address, uint8_t reg_address, uint8_t const * data, uint16_t length)
{
	ret_code_t ret;
	uint8_t buffer[200];
	memcpy(buffer, &reg_address, 1);
	memcpy(buffer + 1, data, length);
	twi0_xfer_done = false;
	ret = nrf_drv_twi_tx(&m_twi_master, dev_address, buffer, 1+length, false);
//	APP_ERROR_CHECK(ret);
	u16 waitTime25us = 0; //250Kbps 1byte估算40us
	while (twi0_xfer_done == false && (waitTime25us++) < (length+2+8))
		nrf_delay_us(40);
	twi0_xfer_done = false;
	if(ret != NRF_SUCCESS)
		twi_master_init(1);
}

void read_ad_conversion(uint8_t reg_address, uint8_t * data)
{
	ret_code_t ret;
	uint8_t adcReg =0;
	uint8_t buffer[10] = {0};
	memcpy(buffer, &reg_address, 1);
	drv_i2c_write(MS5837_I2C_ADDRESS, reg_address, &buffer[2], 0);
	nrf_delay_ms(12);
	drv_i2c_read(MS5837_I2C_ADDRESS, adcReg, data, 3);
}


bool hrs_iic_init(uint8_t sda_pin,uint8_t scl_pin)
{
    // Configure both pins to output Standard 0, No-drive (open-drain) 1

    sda_hrs =sda_pin;
    scl_hrs=scl_pin;
	
    TWI_SDA_STANDARD0_NODRIVE1_HRS();
    TWI_SCL_STANDARD0_NODRIVE1_HRS(); /*lint !e416 "Creation of out of bounds pointer" */

    // Configure SCL as output
		TWI_SCL_OUTPUT_HRS();
    TWI_SCL_HIGH_HRS();

    // Configure SDA as output
		TWI_SDA_OUTPUT_HRS();
    TWI_SDA_HIGH_HRS();
	
    return twi_master_clear_bus();
}

bool hrs_iic_transfer(uint8_t address, uint8_t * data, uint16_t data_length, bool issue_stop_condition)
{
    bool transfer_succeeded = true;


    transfer_succeeded &= twi_master_issue_startcondition();
    transfer_succeeded &= twi_master_clock_byte(address);

    if (address & TWI_READ_BIT_HRS)
    {
        /* Transfer direction is from Slave to Master */
        while (data_length-- && transfer_succeeded)
        {
            // To indicate to slave that we've finished transferring last data byte
            // we need to NACK the last transfer.
            if (data_length == 0)
            {
                transfer_succeeded &= twi_master_clock_byte_in(data, (bool)false);
            }
            else
            {
                transfer_succeeded &= twi_master_clock_byte_in(data, (bool)true);
            }
            data++;
        }
    }
    else
    {
        /* Transfer direction is from Master to Slave */
        while (data_length-- && transfer_succeeded)
        {
            transfer_succeeded &= twi_master_clock_byte(*data);
            data++;
        }
    }

    if (issue_stop_condition || !transfer_succeeded)
    {
        transfer_succeeded &= twi_master_issue_stopcondition();
    }

    return transfer_succeeded;
}

/**
 * @brief Function for detecting stuck slaves and tries to clear the bus.
 *
 * @return
 * @retval false Bus is stuck.
 * @retval true Bus is clear.
 */
static bool twi_master_clear_bus(void)
{
    bool bus_clear;
		static uint8_t statusW,statusA;
    uint_fast8_t i;
    TWI_SDA_HIGH_HRS();
    TWI_SCL_HIGH_HRS();
    TWI_DELAY_HRS();

    if (TWI_SDA_READ_HRS() == 1 && TWI_SCL_READ_HRS() == 1)
    {
        bus_clear = true;
    }
    else if (TWI_SCL_READ_HRS() == 1)
    {
        bus_clear = false;
        // Clock max 18 pulses worst case scenario(9 for master to send the rest of command and 9 for slave to respond) to SCL line and wait for SDA come high
        for ( i = 18; i--;)
        {
            TWI_SCL_LOW_HRS();
            TWI_DELAY_HRS();
            TWI_SCL_HIGH_HRS();
            TWI_DELAY_HRS();

            if (TWI_SDA_READ_HRS() == 1)
            {
                bus_clear = true;
                break;
            }
        }
    }
    else
    {
        bus_clear = false;
    }

    return bus_clear;
}

/**
 * @brief Function for issuing TWI START condition to the bus.
 *
 * START condition is signaled by pulling SDA low while SCL is high. After this function SCL and SDA will be low.
 *
 * @return
 * @retval false Timeout detected
 * @retval true Clocking succeeded
 */
static bool twi_master_issue_startcondition(void)
{
    // Make sure both SDA and SCL are high before pulling SDA low.
    TWI_SDA_HIGH_HRS();
    TWI_DELAY_HRS();
    if (!twi_master_wait_while_scl_low())
    {
        return false;
    }

    TWI_SDA_LOW_HRS();
    TWI_DELAY_HRS();

    // Other module function expect SCL to be low
    TWI_SCL_LOW_HRS();
    TWI_DELAY_HRS();

    return true;
}

/**
 * @brief Function for issuing TWI STOP condition to the bus.
 *
 * STOP condition is signaled by pulling SDA high while SCL is high. After this function SDA and SCL will be high.
 *
 * @return
 * @retval false Timeout detected
 * @retval true Clocking succeeded
 */
static bool twi_master_issue_stopcondition(void)
{
    TWI_SDA_LOW_HRS();
    TWI_DELAY_HRS();
    if (!twi_master_wait_while_scl_low())
    {
        return false;
    }

    TWI_SDA_HIGH_HRS();
    TWI_DELAY_HRS();

    return true;
}

/**
 * @brief Function for clocking one data byte out and reads slave acknowledgment.
 *
 * Can handle clock stretching.
 * After calling this function SCL is low and SDA low/high depending on the
 * value of LSB of the data byte.
 * SCL is expected to be output and low when entering this function.
 *
 * @param databyte Data byte to clock out.
 * @return
 * @retval true Slave acknowledged byte.
 * @retval false Timeout or slave didn't acknowledge byte.
 */
static bool twi_master_clock_byte(uint_fast8_t databyte)
{
    uint_fast8_t i;
    bool transfer_succeeded = true;

    /** @snippet [TWI SW master write] */
    // Make sure SDA is an output
    TWI_SDA_OUTPUT_HRS();

    // MSB first
    for ( i = 0x80; i != 0; i >>= 1)
    {
        TWI_SCL_LOW_HRS();
        TWI_DELAY_HRS();

        if (databyte & i)
        {
            TWI_SDA_HIGH_HRS();
        }
        else
        {
            TWI_SDA_LOW_HRS();
        }

        if (!twi_master_wait_while_scl_low())
        {
            transfer_succeeded = false; // Timeout
            break;
        }
    }

    // Finish last data bit by pulling SCL low
    TWI_SCL_LOW_HRS();
    TWI_DELAY_HRS();

    /** @snippet [TWI SW master write] */

    // Configure TWI_SDA pin as input for receiving the ACK bit
    TWI_SDA_INPUT_HRS();

    // Give some time for the slave to load the ACK bit on the line
    TWI_DELAY_HRS();

    // Pull SCL high and wait a moment for SDA line to settle
    // Make sure slave is not stretching the clock
    transfer_succeeded &= twi_master_wait_while_scl_low();

    // Read ACK/NACK. NACK == 1, ACK == 0
    transfer_succeeded &= !(TWI_SDA_READ_HRS());

    // Finish ACK/NACK bit clock cycle and give slave a moment to release control
    // of the SDA line
    TWI_SCL_LOW_HRS();
    TWI_DELAY_HRS();

    // Configure TWI_SDA pin as output as other module functions expect that
    TWI_SDA_OUTPUT_HRS();

    return transfer_succeeded;
}


/**
 * @brief Function for clocking one data byte in and sends ACK/NACK bit.
 *
 * Can handle clock stretching.
 * SCL is expected to be output and low when entering this function.
 * After calling this function, SCL is high and SDA low/high depending if ACK/NACK was sent.
 *
 * @param databyte Data byte to clock out.
 * @param ack If true, send ACK. Otherwise send NACK.
 * @return
 * @retval true Byte read succesfully
 * @retval false Timeout detected
 */
static bool twi_master_clock_byte_in(uint8_t *databyte, bool ack)
{
    uint_fast8_t i;
    uint_fast8_t byte_read          = 0;
    bool         transfer_succeeded = true;

    /** @snippet [TWI SW master read] */
    // Make sure SDA is an input
    TWI_SDA_INPUT_HRS();

    // SCL state is guaranteed to be high here

    // MSB first
    for ( i = 0x80; i != 0; i >>= 1)
    {
        if (!twi_master_wait_while_scl_low())
        {
            transfer_succeeded = false;
            break;
        }

        if (TWI_SDA_READ_HRS())
        {
            byte_read |= i;
        }
        else
        {
            // No need to do anything
        }

        TWI_SCL_LOW_HRS();
        TWI_DELAY_HRS();
    }

    // Make sure SDA is an output before we exit the function
    TWI_SDA_OUTPUT_HRS();
    /** @snippet [TWI SW master read] */

    *databyte = (uint8_t)byte_read;

    // Send ACK bit

    // SDA high == NACK, SDA low == ACK
    if (ack)
    {

        TWI_SDA_LOW_HRS();
    }
    else
    {

        TWI_SDA_HIGH_HRS();
    }

    // Let SDA line settle for a moment
    TWI_DELAY_HRS();

    // Drive SCL high to start ACK/NACK bit transfer
    // Wait until SCL is high, or timeout occurs
    if (!twi_master_wait_while_scl_low())
    {
        transfer_succeeded = false; // Timeout
    }

    // Finish ACK/NACK bit clock cycle and give slave a moment to react

    TWI_SCL_LOW_HRS();
    TWI_DELAY_HRS();

    return transfer_succeeded;
}


/**
 * @brief Function for pulling SCL high and waits until it is high or timeout occurs.
 *
 * SCL is expected to be output before entering this function.
 * @note If TWI_MASTER_TIMEOUT_COUNTER_LOAD_VALUE is set to zero, timeout functionality is not compiled in.
 * @return
 * @retval true SCL is now high.
 * @retval false Timeout occurred and SCL is still low.
 */
static bool twi_master_wait_while_scl_low(void)
{
#if TWI_MASTER_TIMEOUT_COUNTER_LOAD_VALUE_HRS != 0
    uint32_t volatile timeout_counter = TWI_MASTER_TIMEOUT_COUNTER_LOAD_VALUE_HRS;
#endif

    // Pull SCL high just in case if something left it low
    TWI_SCL_HIGH_HRS();
    TWI_DELAY_HRS();

    while (TWI_SCL_READ_HRS() == 0)
    {
        // If SCL is low, one of the slaves is busy and we must wait
        
#if TWI_MASTER_TIMEOUT_COUNTER_LOAD_VALUE_HRS != 0
		IIC_DELAY(20);
		
//		TWI_DELAY_HRS();
        if (timeout_counter-- == 0)
        {
			
            // If timeout_detected, return false
            return false;
        }
#endif
    }

    return true;
}
