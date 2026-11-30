#include "uart.h"

#include "icm426xx_user.h"
#include "stdarg.h"
#include "user_ble_api.h"

static uint8_t uartCloseFlag = 0;
void uart_error_handle(app_uart_evt_t * p_event)
{
    uint8_t cr;
    if (p_event->evt_type == APP_UART_FIFO_ERROR)
    {
        APP_ERROR_HANDLER(p_event->data.error_code);
    }
	//
    else if (p_event->evt_type == APP_UART_DATA_READY)
    {
		app_uart_get(&cr);
    }
}



void user_uart_config(u32 uart_baudrate)
{
	ret_code_t err_code;
  
  user_app_uart_close();

  const app_uart_comm_params_t comm_params =
  {
    RX_PIN_NUMBER,//
    TX_PIN_NUMBER,//
    RTS_PIN_NUMBER,//
    CTS_PIN_NUMBER,//
    APP_UART_FLOW_CONTROL_DISABLED,//
    false,//
    uart_baudrate
  };
  //
  APP_UART_FIFO_INIT(&comm_params,
                         UART_RX_BUF_SIZE,
                         UART_TX_BUF_SIZE,
                         uart_error_handle,
                         APP_IRQ_PRIORITY_LOWEST,
                         err_code);	
	uartCloseFlag = 0;
}

void user_app_uart_close(void)
{
	if(uartCloseFlag == 0)
	{
		app_uart_close();
		uartCloseFlag =1;
	}

}

void send_app_uart_data(u8 *data_array, u16 length)
{
	if(uartCloseFlag == 0)
	{
		for(u16 i=0;i < length;i++)
		{
			while (app_uart_put(data_array[i]) != NRF_SUCCESS);
		}
	}
}

void uart_printf(const char *format,...)
{
	uint8_t str[256];
	va_list arg;
	uint16_t cnt;
	va_start(arg, format);
	cnt = vsprintf(str,format,arg);
	if(cnt >= 256){
		uint8_t *p = "uart_printf Out Of Memory";
		ble_or_uart_printf(p,strlen(p));
	}
	ble_or_uart_printf((u8 *)str,cnt);
	va_end(arg);
}

log_ring_buffer_t logRingBuffer = {0};
void put_ring_log(u8 * dataBuffer,u16 length)
{
	for(u16 i=0; i< length;i++)
	{
		logRingBuffer.logBuffer[logRingBuffer.writePointF] = dataBuffer[i];
		logRingBuffer.writePointF = ((logRingBuffer.writePointF+1)%LOG_BUFFER_LEN);
	}
}

void send_ring_log(void)
{
	static u8 sendBufferTemp[400];
	u16 sendBufferLen = 0;
	while(logRingBuffer.readPointF != logRingBuffer.writePointF)
	{
		sendBufferTemp[sendBufferLen] = logRingBuffer.logBuffer[logRingBuffer.readPointF];
		logRingBuffer.readPointF = ((logRingBuffer.readPointF+1)%LOG_BUFFER_LEN);
		sendBufferLen++;
	}
	if(sendBufferLen)
	{
		ble_or_uart_printf(sendBufferTemp,sendBufferLen);
		sendBufferLen = 0;
	}
	
}