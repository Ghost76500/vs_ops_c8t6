#include "cycle_task.h"
#include "bsp_encoder.h"
#include <stdint.h>
#include "bmi088.h"
#include "bsp_can.h"
#include "stm32f1xx_hal_gpio.h"
#include "CAN_transmit.h"

uint8_t flag_chassis_task_40ms = 0;
volatile uint8_t raw_read_flag = 0;
volatile uint8_t bmi088_data_send_flag = 0;
volatile uint8_t ops_send_data_flag = 0;
volatile uint8_t chassis_solution_update_flag = 0;

static void cycle_task_20ms(void);
static void cycle_task_40ms(void);
static void cycle_task_100ms(void);
static void cycle_task_2ms(void);
static void cycle_task_5ms(void);

/* 中断调度周期任务
 * TIM7 1ms  1khz
 * 
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4)
    {
        //GPIOA->BSRR = GPIO_PIN_2;
        Key_Scan_1ms(); // 按键扫描函数，每1ms调用一次
        cycle_task_20ms(); // 调用20ms周期任务
        cycle_task_40ms(); // 调用40ms周期任务
        cycle_task_100ms(); // 调用100ms周期任务
        cycle_task_2ms(); // 调用2ms周期任务
        cycle_task_5ms(); // 调用5ms周期任务
        //GPIOA->BRR  = GPIO_PIN_2;
    }
}

/* 中断调度周期任务
 * 5ms任务
 * 
 */
static void cycle_task_5ms(void)
{
    static uint8_t counter_5ms = 0;
    counter_5ms++;
    if (counter_5ms >= 5) // 5ms 到达
    {
        counter_5ms = 0;
    } else {
        return; // 未到5ms，直接返回
    }

    /*---------在这里添加5ms周期任务的代码---------*/
    //GPIOA->BSRR = GPIO_PIN_3;
    
    //GPIOA->BRR  = GPIO_PIN_3;
}

/* 中断调度周期任务
 * 20ms任务
 * 获取encoder_motor_t指针
 */
static void cycle_task_20ms(void)
{
    static uint8_t counter_20ms = 0;
    counter_20ms++;
    if (counter_20ms >= 20) // 20ms 到达
    {
        counter_20ms = 0;
    } else {
        return; // 未到20ms，直接返回
    }

    /*---------在这里添加20ms周期任务的代码---------*/
    
    ops_send_data_flag = 1;
    raw_read_flag = 1;
}

/* 中断调度周期任务
 * 40ms任务
 * 
 */
 static void cycle_task_40ms(void)
 {
     static uint8_t counter_40ms = 0;
     counter_40ms++;
     if (counter_40ms >= 40) // 40ms 到达
     {
         counter_40ms = 0;
     } else {
         return; // 未到40ms，直接返回
     }

     /*---------在这里添加40ms周期任务的代码---------*/
     //bmi088_data_send_flag = 1; // yaw轴测试用
     
 }

/* 中断调度周期任务
* 100ms任务
* 
*/

static void cycle_task_100ms(void)
{
    static uint8_t counter_100ms = 0;
    counter_100ms++;
    if (counter_100ms >= 100) // 100ms 到达
    {
        counter_100ms = 0;
    } else {
        return; // 未到100ms，直接返回
    }

    /*---------在这里添加100ms周期任务的代码---------*/
    
    
    
}

/* 中断调度周期任务
* 2ms任务
* 
*/
void cycle_task_2ms(void)
{
    static uint8_t counter_2ms = 0;
    counter_2ms++;
    if (counter_2ms >= 2) // 2ms 到达
    {
        counter_2ms = 0;
    } else {
        return; // 未到2ms，直接返回
    }

    /*---------在这里添加2ms周期任务的代码---------*/
    //GPIOA->BSRR = GPIO_PIN_3;  // PA3 拉高 —— 开始计时
    BMI088_Data_Update();
    encoder_update_all();
    chassis_solution_update_flag = 1;
    //GPIOA->BRR  = GPIO_PIN_3;  // PA3 拉低 —— 结束计时
    
    
}
    