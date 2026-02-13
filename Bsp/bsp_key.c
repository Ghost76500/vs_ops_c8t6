/**
 * @file    bsp_key.c
 * @brief   按键驱动模块实现
 */
#include "bsp_key.h"
#include "bmi088.h"
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_gpio.h"
#include <stdio.h> // 用于printf
#include "bsp_led.h"
#include "stm32f1xx_hal_tim.h"
#include "tim.h"
#include "usart.h"
#include "MahonyAHRS.h"

/* ================== 私有类型定义 ================== */

typedef struct
{
    GPIO_TypeDef* port;     // GPIO端口
    uint16_t      pin;      // GPIO引脚
    uint16_t      cnt;      // 消抖计数器
    uint8_t       lock;     // 自锁标志
    uint8_t       flag;     // 按下标志
    GPIO_PinState valid_level; // 有效电平（按下是高还是低）
} Key_t;

/* ================== 硬件配置数组 ================== */
static Key_t keys[KEY_COUNT] = {
    /* KEY_ID_0 */
    {GPIOA, GPIO_PIN_8,  0, 0, 0, GPIO_PIN_RESET}, // 假设PA8按下是低电平(RESET)
    /* KEY_ID_1 */
    {GPIOB, GPIO_PIN_15,  0, 0, 0, GPIO_PIN_RESET}, // 假设PA9按下是低电平(RESET)

};

/* ================== 函数实现 ================== */

/**
 * @brief  按键扫描 (ISR上下文)
 * @note   每1ms调用一次，只负责置位标志，不执行具体耗时业务
 */
void Key_Scan_1ms(void)
{
    for (uint8_t i = 0; i < KEY_COUNT; i++)
    {
        // 读取引脚并判断是否为有效电平
        if (HAL_GPIO_ReadPin(keys[i].port, keys[i].pin) == keys[i].valid_level)
        {
            if (keys[i].cnt < 25)
            {
                keys[i].cnt++;
            }

            if (keys[i].cnt >= 20) // 消抖确认
            {
                if (keys[i].lock == 0)
                {
                    keys[i].flag = 1; // 置位标志
                    keys[i].lock = 1; // 上锁
                }
            }
        }
        else
        {
            keys[i].cnt = 0;
            keys[i].lock = 0; // 解锁
        }
    }
}

/**
 * @brief  具体的按键功能执行 (Task上下文)
 * @note   在这里写 printf, LED翻转, 电机控制等逻辑
 */
static void Key_Execute_Action(Key_ID_t key_id)
{
    switch (key_id)
    {
        case KEY_ID_0:
        HAL_Delay(500);
        BMI088_Calibrate_Short();
        //Mahony_SetYaw(10);


            break;

        case KEY_ID_1:
        HAL_Delay(500);
        BMI088_SetYawRad(0);


            break;

        case KEY_ID_2:


            break;

        case KEY_ID_3:


            break;


        case KEY_ID_4:
        

            
            break; 

        default:
            break;
    }
}

/**
 * @brief  按键循环处理
 * @note   放在 main while(1) 中，轮询标志位
 */
void Key_Handle_Loop(void)
{
    for (uint8_t i = 0; i < KEY_COUNT; i++)
    {
        if (keys[i].flag == 1)
        {
            keys[i].flag = 0; // 清除标志，防止重复执行
            
            // 执行具体的动作
            Key_Execute_Action((Key_ID_t)i);
        }
    }
}