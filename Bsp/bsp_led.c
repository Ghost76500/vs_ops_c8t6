#include "bsp_led.h"
#include "stm32f1xx_hal.h"
#include "gpio.h"

/* LED 端口/引脚映射表，顺序与编号一一对应 */
static GPIO_TypeDef* const led_port[LED_NUM] = { LED1_GPIO_Port, LED2_GPIO_Port, LED3_GPIO_Port };
static const uint16_t      led_pin[LED_NUM]  = { LED1_Pin,       LED2_Pin,       LED3_Pin       };

/* 初始化 LED 引脚 */
void LED_Init(void)
{
    for (uint8_t i = 0; i < LED_NUM; i++) {
        HAL_GPIO_WritePin(led_port[i], led_pin[i], LED_OFF_STATE);
    }
}

/* 打开指定编号的 LED */
void bsp_led_on(uint8_t led_id)
{
    if (led_id >= LED_NUM) return;
    HAL_GPIO_WritePin(led_port[led_id], led_pin[led_id], LED_ON_STATE);
}

void bsp_led_off(uint8_t led_id)
{
    if (led_id >= LED_NUM) return;
    HAL_GPIO_WritePin(led_port[led_id], led_pin[led_id], LED_OFF_STATE);
}

void bsp_led_toggle(uint8_t led_id)
{
    if (led_id >= LED_NUM) return;
    HAL_GPIO_TogglePin(led_port[led_id], led_pin[led_id]);
}