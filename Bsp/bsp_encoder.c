#include "bsp_encoder.h"
#include "tim.h"
#include <stdint.h>


encoder_motor_t encoder_motor[3];

/*-----------------------------------内部函数声明-----------------------------------*/

/**
 * @brief  
 * @param  
 * @retval 
 */
static int16_t Read_Pulse_Count(TIM_HandleTypeDef *htim);

/**
 * @brief  
 * @param  
 * @retval 
 */
static int16_t read_speed_motor(uint8_t motor_id);

/**
 * @brief  
 * @param  
 * @retval 
 */
static void encoder_update_speed(uint8_t motor_id);



/*-----------------------------------函数实现-----------------------------------*/

/**
 * @brief  初始化编码器
 * @param  none
 * @retval none
 */
void bsp_encoder_init(void)
{
	HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
}

/**
 * @brief  读取编码器脉冲计数
 * @param  htim 定时器句柄
 * @retval none
 */
static int16_t Read_Pulse_Count(TIM_HandleTypeDef *htim)
{
	int16_t temp;
	temp=(int16_t)__HAL_TIM_GetCounter(htim);
	__HAL_TIM_SetCounter(htim,0);
  
	return temp;
}

/**
 * @brief  增量式编码器速度读取
 * @param  motor_num 编码器编号
 * @retval none
 */
static int16_t read_speed_motor(uint8_t motor_num)
{
	int16_t encoder_delta;;
	switch(motor_num)
	{
		case 1: encoder_delta = Read_Pulse_Count(&htim2);break;
		case 2: encoder_delta = Read_Pulse_Count(&htim3);break;
		default: encoder_delta = 0;break;
	}
	return encoder_delta;
}

/**
 * @brief  更新指定编码器速度和位置
 * @param  motor_num 编码器编号
 * @retval none
 */
static void encoder_update_speed(uint8_t motor_id)
{
	if (motor_id < 1 || motor_id > 2)
	{
		return;
	}
	int16_t delta_pulse = read_speed_motor(motor_id);
	encoder_motor[motor_id - 1].encoder_speed = delta_pulse;
	encoder_motor[motor_id - 1].wheel_speed = delta_pulse * OPS_ENCODER_DELTA_TO_VECTOR_SEN;
	
	// 累计脉冲位置并转换为轮端位移(mm)
	encoder_motor[motor_id - 1].encoder_pulse += (int32_t)delta_pulse;
	encoder_motor[motor_id - 1].wheel_distance = encoder_motor[motor_id - 1].encoder_pulse * OPS_ENCODER_PULSE_TO_DISTANCE_M;
}

/**
 * @brief  在周期中断中更新所有编码器速度和位置
 * @param  none
 * @retval none
 */
void encoder_update_all(void)
{
	for (uint8_t i = 1; i <= 2; i++)
	{
		encoder_update_speed(i);
	}
}

/**
 * @brief  读取缓存中的电机速度
 * @param  motor_id 编码器编号
 * @retval none
 */
int16_t encoder_get_speed(uint8_t motor_id)
{
	if (motor_id < 1 || motor_id > 2)
	{
		return 0;
	}
	return encoder_motor[motor_id - 1].encoder_speed;
}

/**
 * @brief  读取缓存中的轮端速度
 * @param  motor_id 编码器编号
 * @retval none
 */
int16_t wheel_get_speed(uint8_t motor_id)
{
	if (motor_id < 1 || motor_id > 2)
	{
		return 0;
	}
	return encoder_motor[motor_id - 1].wheel_speed;
}

/**
 * @brief  读取累计脉冲位置
 * @param  motor_id 编码器编号
 * @retval none
 */
int32_t encoder_get_position(uint8_t motor_id)
{
	if (motor_id < 1 || motor_id > 2)
	{
		return 0;
	}
	return encoder_motor[motor_id - 1].encoder_pulse;
}

/**
 * @brief  读取轮端位移(m)
 * @param  motor_id 编码器编号
 * @retval none
 */
float wheel_get_distance(uint8_t motor_id)
{
	if (motor_id < 1 || motor_id > 2)
	{
		return 0.0f;
	}
	return encoder_motor[motor_id - 1].wheel_distance;
}

/**
 * @brief  重置编码器位置
 * @param  motor_id 编码器编号
 * @retval none
 */
void encoder_reset_position(uint8_t motor_id)
{
	if (motor_id < 1 || motor_id > 2)
	{
		return;
	}
	encoder_motor[motor_id - 1].encoder_pulse = 0;
	encoder_motor[motor_id - 1].wheel_distance = 0.0f;
}

/**
 * @brief  重置所有编码器位置
 * @param  none
 * @retval none
 */
void encoder_reset_position_all(void)
{
	for (uint8_t i = 1; i <= 2; i++)
	{
		encoder_motor[i - 1].encoder_pulse = 0;
		encoder_motor[i - 1].wheel_distance = 0.0f;
	}
}

/**
 * @brief  设置编码器位置(脉冲数)
 * @param  motor_id 编码器编号
 * @retval none
 */
void encoder_set_position(uint8_t motor_id, int32_t position)
{
	if (motor_id < 1 || motor_id > 2)
	{
		return;
	}
	encoder_motor[motor_id - 1].encoder_pulse = position;
	encoder_motor[motor_id - 1].wheel_distance = encoder_motor[motor_id - 1].encoder_pulse * OPS_ENCODER_PULSE_TO_DISTANCE_M;
}

/**
 * @brief  设置编码器位置(米)
 * @param  motor_id 编码器编号
 * @retval none
 */
void encoder_set_position_m(uint8_t motor_id, float position_m)
{
	if (motor_id < 1 || motor_id > 2)
	{
		return;
	}
	encoder_motor[motor_id - 1].wheel_distance = position_m;
	encoder_motor[motor_id - 1].encoder_pulse = (int32_t)(position_m / OPS_ENCODER_PULSE_TO_DISTANCE_M);
}