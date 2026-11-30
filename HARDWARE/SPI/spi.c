#include "spi.h"
#include "signal.h"
#include "sdk_config.h"

#include "Icm426xxDriver_HL.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
//#include "system.h"
#define SPI_INSTANCE  0 /**< SPI instance index. */
#define SPI_INSTANCE1 1
#define SPI_INSTANCE2 2
//////////////////////////////////////////////////////////////////////////////////	 

////////////////////////////////////////////////////////////////////////////////// 	 
//������SPIģ��ĳ�ʼ�����룬���ó�����ģʽ 						  
//SPI�ڳ�ʼ��
//�������Ƕ�SPI1�ĳ�ʼ��

static nrfx_spim_t               driver_spim3 = NRFX_SPIM_INSTANCE(3); //��ʼ��SPIM��������ʵ��
static nrfx_spim_xfer_desc_t     driver_spim_xfer;      //��ʼ������������

//nrf_drv_spi_t spi0 =NRF_DRV_SPI_INSTANCE(SPI_INSTANCE);
//nrf_drv_spi_t spi1 =NRF_DRV_SPI_INSTANCE(SPI_INSTANCE1);
nrf_drv_spi_t spi2 =NRF_DRV_SPI_INSTANCE(SPI_INSTANCE2);
static nrfx_spim_t               driver_spim1 = NRFX_SPIM_INSTANCE(1); //��ʼ��SPIM��������ʵ��

volatile u8 spim1_xfer_done=1;
static uint32_t spi1m_cs_pin = 0;
static TaskHandle_t spim1_waiter = NULL;
static SemaphoreHandle_t spim1_mutex = NULL;
static uint8_t spim1_rx_buffer[ICM426XX_FIFO_MIRRORING_SIZE + 1];
static uint8_t spim1_tx_buffer[512];

void spim1_rtos_init(void)
{
    if (spim1_mutex == NULL) {
        spim1_mutex = xSemaphoreCreateMutex();
        configASSERT(spim1_mutex != NULL);
    }
}

static void spim1_lock(void)
{
    if (spim1_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        BaseType_t ok = xSemaphoreTake(spim1_mutex, portMAX_DELAY);
        configASSERT(ok == pdTRUE);
    }
}

static void spim1_unlock(void)
{
    if (spim1_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        BaseType_t ok = xSemaphoreGive(spim1_mutex);
        configASSERT(ok == pdTRUE);
    }
}

static void spim1_prepare_wait(void)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        (void)ulTaskNotifyTake(pdTRUE, 0);
        spim1_waiter = xTaskGetCurrentTaskHandle();
    }
    spim1_xfer_done = 0;
}

static void spim1_wait_done(void)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    } else {
        while (!spim1_xfer_done) { }
    }
    spim1_waiter = NULL;
}

void spim1_event_handler(nrfx_spim_evt_t const * p_event,
                         void * p_context)
{
    BaseType_t higher_priority_task_woken = pdFALSE;
    nrf_gpio_pin_set(spi1m_cs_pin);
    spim1_xfer_done = 1;
    if (spim1_waiter != NULL) {
        vTaskNotifyGiveFromISR(spim1_waiter, &higher_priority_task_woken);
        portYIELD_FROM_ISR(higher_priority_task_woken);
    }
}

/*	
spi0~2:���8MMbps
spi3�����32Mbps��ֻ����Easy DMA�³���8Mbps��
*/
void SPIMx_Init(u8 spmx_instance, int frequency)
{
//	nrf_drv_spi_config_t spi0_config = NRF_DRV_SPI_DEFAULT_CONFIG;
	nrf_drv_spi_config_t spi1_config = NRF_DRV_SPI_DEFAULT_CONFIG;
	nrf_drv_spi_config_t spi2_config = NRF_DRV_SPI_DEFAULT_CONFIG;
	nrfx_spim_config_t  driver_spi_config = NRFX_SPIM_DEFAULT_CONFIG;
    if(spmx_instance == SPIM1_INSTANCE) //LCD GD2312
   {
		nrfx_spim_uninit(&driver_spim1);
		nrf_delay_ms(10); 
		driver_spi_config.sck_pin        = IMU_SCK_PIN;
		driver_spi_config.mosi_pin       = IMU_MOSI_PIN ;
		driver_spi_config.miso_pin       = IMU_MISO_PIN ;
		driver_spi_config.ss_pin         = NRFX_SPIM_PIN_NOT_USED;       //????cs
		driver_spi_config.irq_priority   = NRFX_SPIM_DEFAULT_CONFIG_IRQ_PRIORITY;
		driver_spi_config.frequency      = frequency;            //??
		driver_spi_config.mode           = NRF_SPIM_MODE_0;              //?? SCK?,?????
	   
		APP_ERROR_CHECK(nrfx_spim_init(&driver_spim1, &driver_spi_config, spim1_event_handler, NULL));	

		nrf_gpio_cfg_output(IMU_SS1_PIN);
		nrf_gpio_pin_set(IMU_SS1_PIN);
   }
   else if(spmx_instance == SPIM2_INSTANCE) //DW1000
   {
//	  nrf_drv_spi_uninit(&spi2);

//      spi2_config.ss_pin   = UWB_SS_PIN;
//      spi2_config.miso_pin = UWB_MISO_PIN;
//      spi2_config.mosi_pin = UWB_MOSI_PIN;
//      spi2_config.sck_pin  = UWB_SCK_PIN;
//      spi2_config.frequency = frequency;
//      APP_ERROR_CHECK(nrf_drv_spi_init(&spi2, &spi2_config, NULL, NULL));
		 
   }
	else if(spmx_instance == SPIM3_INSTANCE) //ֻ��SPIM3�����ܵ�32MHz ֧�ֵ��豸��DW3000
   {
			uint8_t miso_pin;
			nrfx_spim_uninit(&driver_spim3);
		 
			nrf_delay_ms(10);
			driver_spi_config.sck_pin        = UWB_SCK_PIN;
			driver_spi_config.mosi_pin       = UWB_MOSI_PIN;
			driver_spi_config.miso_pin       = UWB_MISO_PIN;
			driver_spi_config.ss_pin         = UWB_SS_PIN;       //��������cs
			driver_spi_config.irq_priority   = NRFX_SPIM_DEFAULT_CONFIG_IRQ_PRIORITY;
			driver_spi_config.frequency      = frequency;            //�ٶ�
			driver_spi_config.mode           = NRF_SPIM_MODE_0;              //ģʽ SCK�ߣ������ش���
			APP_ERROR_CHECK(nrfx_spim_init(&driver_spim3, &driver_spi_config, NULL, NULL));
			nrf_gpio_cfg_output(UWB_SS_PIN);
			nrf_gpio_pin_set(UWB_SS_PIN);
			spi_imu_uninit(); //���͹����õģ�Ŀǰ����Ӱ��SPI3������ʹ�á�
   }
}

void  spi_imu_uninit(void)
{
	
//	*(volatile uint32_t *)0x4002F004 = 1;
//	nrfx_spim_uninit(&driver_spim3);
}

void  spi_uwb_uninit(void)
{
	nrf_drv_spi_uninit(&spi2);
	nrf_gpio_cfg_default(UWB_SS_PIN);
}

void  spi_lcd_uninit(void)
{
	nrfx_spim_uninit(&driver_spim1);
	nrf_gpio_cfg_default(LCD_SS_PIN);
	nrf_gpio_cfg_default(FLASH_SS_PIN);
}

int8_t nrf_spim3_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *write_data, uint16_t len)
{
	uint8_t alignedBuffer[512] = {0};
	uint8_t rxBuffer[512] = {0};
	uint8_t * rxPoint,* txPoint;
	memcpy(alignedBuffer, &reg_addr, 1);
	memcpy(alignedBuffer+1, write_data, len);

	len = len + 1;
	nrf_gpio_pin_clear(dev_addr);
//	while(true)
	{
		if(len <= 255)
		{
			driver_spim_xfer.tx_length   = len;
			driver_spim_xfer.p_tx_buffer = alignedBuffer;
			driver_spim_xfer.rx_length   = 0;
			driver_spim_xfer.p_rx_buffer = rxBuffer;
			APP_ERROR_CHECK(nrfx_spim_xfer(&driver_spim3, &driver_spim_xfer, 0));
//			break;
		}
	}
	nrf_gpio_pin_set(dev_addr);	
	spi_imu_uninit(); //���͹����õģ�Ŀǰ����Ӱ��SPI3������ʹ�á�
	return 0;
}

int8_t nrf_spim3_transfer(uint32_t pin_number, uint8_t * p_tx_buffer, uint16_t tx_buffer_length, uint8_t * p_rx_buffer,uint16_t rx_buffer_length)
{
	u8 rxBuffer[1024];
	nrfx_spim_xfer_desc_t     driver_spim3_xfer;      //��ʼ������������
	
//	nrf_gpio_pin_clear(pin_number);
	
//	spi3m_cs_pin = pin_number;
	driver_spim3_xfer.tx_length   = tx_buffer_length + rx_buffer_length;
	driver_spim3_xfer.p_tx_buffer = p_tx_buffer;
	driver_spim3_xfer.rx_length   = tx_buffer_length + rx_buffer_length;
	driver_spim3_xfer.p_rx_buffer = rxBuffer;
	if(rx_buffer_length == 0)
	{
		driver_spim3_xfer.rx_length   = 0;
		driver_spim3_xfer.p_rx_buffer = 0;
	}
	
//	spim3_xfer_done = 0;
	//nrf_gpio_pin_clear(pin_number);
	APP_ERROR_CHECK(nrfx_spim_xfer(&driver_spim3, &driver_spim3_xfer, 0));
	
	if(rx_buffer_length != 0)
	{
		memcpy(p_rx_buffer, &rxBuffer[tx_buffer_length],rx_buffer_length);
	}
//	nrf_gpio_pin_set(pin_number);
	return 0;
}

int8_t nrf_spim3_read(uint8_t dev_addr, uint8_t reg_addr, uint8_t *read_data, uint16_t len)
{
	
	uint8_t alignedBuffer[20] = {0xFF};
	uint8_t rxBuffer[ICM426XX_FIFO_MIRRORING_SIZE + 1] = {0};
	memcpy(alignedBuffer, &reg_addr, 1);
	len = len + 1;
	nrf_gpio_pin_clear(dev_addr);
	
	driver_spim_xfer.tx_length   = 1;
	driver_spim_xfer.p_tx_buffer = alignedBuffer;
	driver_spim_xfer.rx_length   = len;
	driver_spim_xfer.p_rx_buffer = rxBuffer;
	APP_ERROR_CHECK(nrfx_spim_xfer(&driver_spim3, &driver_spim_xfer, 0));

	nrf_gpio_pin_set(dev_addr);	
	memcpy(read_data, &rxBuffer[1], len);
	spi_imu_uninit(); //���͹����õģ�Ŀǰ����Ӱ��SPI3������ʹ�á�
	return 0;
}


int8_t nrf_spim1_transfer(uint32_t pin_number, uint8_t *p_tx_buffer,
                          uint16_t tx_buffer_length, uint8_t *p_rx_buffer,
                          uint16_t rx_buffer_length)
{
    nrfx_spim_xfer_desc_t xfer;
    uint32_t total = (uint32_t)tx_buffer_length + rx_buffer_length;
    if (total > sizeof(spim1_rx_buffer)) return -1;
    spim1_lock();
    spi1m_cs_pin = pin_number;
    xfer.tx_length = tx_buffer_length;
    xfer.p_tx_buffer = p_tx_buffer;
    xfer.rx_length = rx_buffer_length == 0 ? 0 : total;
    xfer.p_rx_buffer = rx_buffer_length == 0 ? NULL : spim1_rx_buffer;
    spim1_prepare_wait();
    nrf_gpio_pin_clear(pin_number);
    APP_ERROR_CHECK(nrfx_spim_xfer(&driver_spim1, &xfer, 0));
    spim1_wait_done();
    if (rx_buffer_length != 0) {
        memcpy(p_rx_buffer, &spim1_rx_buffer[tx_buffer_length], rx_buffer_length);
    }
    spim1_unlock();
    return 0;
}

int8_t nrf_spim1_read(uint32_t dev_addr, uint8_t reg_addr,
                      uint8_t *read_data, uint16_t len)
{
    nrfx_spim_xfer_desc_t xfer;
    uint8_t command = reg_addr;
    if ((uint32_t)len + 1U > sizeof(spim1_rx_buffer)) return -1;
    spim1_lock();
    spi1m_cs_pin = dev_addr;
    xfer.tx_length = 1;
    xfer.p_tx_buffer = &command;
    xfer.rx_length = (uint32_t)len + 1U;
    xfer.p_rx_buffer = spim1_rx_buffer;
    spim1_prepare_wait();
    nrf_gpio_pin_clear(dev_addr);
    APP_ERROR_CHECK(nrfx_spim_xfer(&driver_spim1, &xfer, 0));
    spim1_wait_done();
    memcpy(read_data, &spim1_rx_buffer[1], len);
    spim1_unlock();
    return 0;
}

int8_t nrf_spim1_write(uint32_t dev_addr, uint8_t reg_addr,
                       uint8_t *write_data, uint16_t len)
{
    nrfx_spim_xfer_desc_t xfer;
    if ((uint32_t)len + 1U > 255U) return -1;
    spim1_lock();
    spi1m_cs_pin = dev_addr;
    spim1_tx_buffer[0] = reg_addr;
    memcpy(&spim1_tx_buffer[1], write_data, len);
    xfer.tx_length = (uint32_t)len + 1U;
    xfer.p_tx_buffer = spim1_tx_buffer;
    xfer.rx_length = 0;
    xfer.p_rx_buffer = NULL;
    spim1_prepare_wait();
    nrf_gpio_pin_clear(dev_addr);
    APP_ERROR_CHECK(nrfx_spim_xfer(&driver_spim1, &xfer, 0));
    spim1_wait_done();
    spim1_unlock();
    return 0;
}
