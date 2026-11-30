#ifndef __TASK_HRT_H__
#define __TASK_HRT_H__

#include <stdint.h>
#include <stdbool.h>

extern uint8_t hr_on;

void task_hrt_init(void);
void task_hrt_handler(uint32_t evt, bool is_isr, uint8_t *p_data, uint32_t len);










#endif //__TASK_HRT_H__
