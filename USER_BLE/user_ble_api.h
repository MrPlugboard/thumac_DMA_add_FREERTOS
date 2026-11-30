#ifndef _USER_BLE_API_H
#define _USER_BLE_API_H
#include <string.h>
#include "uwbLib.h"
//#include "UWBPosBroadcastProcessor.h"
extern unsigned char adv_timeout_flag;
void user_ble_init(void);
void ble_or_uart_printf(unsigned char *data_array,unsigned short length);
void user_adv_ble(void);
#endif
