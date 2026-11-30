#ifndef _UART_H
#define _UART_H
#include <stdint.h>
#include <stdbool.h>
#include "nrf_delay.h"
#include "boards.h"
#include "app_uart.h"
#include "exti.h"

#include "uwbLib.h"

#include "nrf_drv_rtc.h"
#include "nrf_nvmc.h"
#if defined (UART_PRESENT)
#include "nrf_uart.h"
#endif
#if defined (UARTE_PRESENT)
#include "nrf_uarte.h"
#endif

#ifdef SHELL_EN	
void get_uart(char *ch);
#endif	

void user_uart_config(u32 uart_baudrate);
void user_app_uart_close(void);
void send_app_uart_data(u8 *data_array, u16 length);
uint8_t receive_user_port_data(u8 * buffer, uint16_t bfLength);
void uart_printf(const char *format,...);

#define LOG_BUFFER_LEN 1000
typedef struct{
        uint8_t logBuffer[LOG_BUFFER_LEN];
        uint16_t logRxNmb;
        uint16_t readPointF;
        uint16_t writePointF;
} log_ring_buffer_t;

void put_ring_log(u8 * dataBuffer,u16 length);
void send_ring_log(void);

u8 uart_command_handle(void);
#define UART_TX_BUF_SIZE 256       //串口发送缓存大小（字节数）
#define UART_RX_BUF_SIZE 256       //串口接收缓存大小（字节数）
#endif
