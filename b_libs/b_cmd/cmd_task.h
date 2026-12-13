
#ifndef __CMD_TASK_H__
#define __CMD_TASK_H__

#include "cmd.h"
#include "ringbuffer.h"
#include "user_ble_api.h"
#include "common.h"


extern ring_buf_t uart_ring_buf;

void cmds_init(void);
void cmds_task(void);
uint8_t cmd_ota_requested(void);
uint8_t cmd_config_reset_requested(void);
void cmd_load_boot_settings(uint8_t fallback_device_id);
uint16_t cmd_tdma_slot_us(void);

void uart_tx(unsigned char data);
void read_uwb_config(void);

extern uwb_config_t uwb_config;

#define THUMAC_UART_MATRIX 0x01U
#define THUMAC_UART_IMU    0x02U
#define THUMAC_UART_UWB    0x04U
#define THUMAC_UART_DIAG   0x10U
extern volatile uint8_t thumac_uart_outputs;
#endif  /* __GM_CLI_H__ */
