#ifndef BSP_LED_H
#define BSP_LED_H

#include "main.h"
#include "gpio.h"

/* ------------------------------------------------------------
 * 用户配置区 根据stm32cubemx中配置修改
 * ------------------------------------------------------------ */
#define LED_NUM            3        /* LED 总数 */

/* 每个 LED 独立配置端口和引脚，支持 GPIOA/GPIOB 混用 */
#define LED1_GPIO_Port     GPIOB
#define LED1_Pin           GPIO_PIN_0
#define LED2_GPIO_Port     GPIOB
#define LED2_Pin           GPIO_PIN_1
#define LED3_GPIO_Port     GPIOB
#define LED3_Pin           GPIO_PIN_2

/* LED 触发电平配置: 1=低电平点亮(共阳), 0=高电平点亮(共阴) */
#define LED_ACTIVE_LOW     1

#if LED_ACTIVE_LOW
  #define LED_ON_STATE     GPIO_PIN_RESET
  #define LED_OFF_STATE    GPIO_PIN_SET
#else
  #define LED_ON_STATE     GPIO_PIN_SET
  #define LED_OFF_STATE    GPIO_PIN_RESET
#endif

/* LED 编号定义 (调用时使用: bsp_led_on(CORE_ONE)) */
#define CORE_ONE           0
#define CORE_TWO           1
#define CORE_THREE         2

/* ------------------------------------------------------------
 * 函数声明（参数为 LED 编号: CORE_ONE / CORE_TWO / CORE_THREE）
 * ------------------------------------------------------------ */
extern void LED_Init(void);
extern void bsp_led_on(uint8_t led_id);
extern void bsp_led_off(uint8_t led_id);
extern void bsp_led_toggle(uint8_t led_id);

#endif
