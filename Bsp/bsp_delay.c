/**
 * @file bsp_delay.c
 * @brief 
 * ----------------------------------------------------------------------------
 * @version 1.0.0.0
 * @author RM
 * @date 2018-12-26
 * @remark 官步初始代码
 * ----------------------------------------------------------------------------
 * @version 1.0.0.1
 * @author 周明杨
 * @date 2024-12-30
 * @remark 优化整体架构
 */

#include "bsp_delay.h"
#include "stm32f1xx_hal.h"

void delay_ms(uint16_t ms)
{
    HAL_Delay(ms);
}

void delay_us(uint16_t us)
{
    
}