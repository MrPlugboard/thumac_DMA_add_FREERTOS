
#ifndef __CMD_TASK_H__
#define __CMD_TASK_H__

#include "cmd.h"
#include "ringbuffer.h"
#include "user_ble_api.h"
#include "common.h"


extern ring_buf_t uart_ring_buf;
extern volatile unsigned short cmd_open_flag;

void cmds_init(void);
void cmds_task(void);
uint8_t cmd_ota_requested(void);
uint8_t cmd_deviceid_reboot_requested(void);
uint8_t parse_comm_package( ring_buf_t* ring_buf_ptr, void ( *cb )( uint8_t, uint8_t, uint8_t* ) );

void uart_tx(unsigned char data);
void read_uwb_config(void);
void write_uwb_config(void);

extern uwb_config_t uwb_config;
extern char resswitch;
#endif  /* __GM_CLI_H__ */
