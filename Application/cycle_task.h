#ifndef CYCLE_TASK_H
#define CYCLE_TASK_H

#include "tim.h"
#include "bsp_key.h"

extern uint8_t flag_chassis_task_40ms;
extern volatile uint8_t raw_read_flag;
extern volatile uint8_t bmi088_data_send_flag;
extern volatile uint8_t ops_send_data_flag;
extern volatile uint8_t chassis_solution_update_flag;


#endif // CYCLE_TASK_H