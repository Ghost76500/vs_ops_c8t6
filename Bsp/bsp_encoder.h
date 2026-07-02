#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include "tim.h"
#include "stdint.h"
#include <stdint.h>

/*-----------------------------------宏定义-----------------------------------*/

// 读取周期  秒 / 毫秒 / 频率
#define CHASSIS_READ_TIME 0.002f
#define CHASSIS_READ_TIME_MS 2.0f
#define CHASSIS_READ_FREQUENCE 500.0f

// 编码器脉冲数转换为轮端物理速度 (m/s) 的系数
// 计算公式: (2 * PI * 轮子半径) / (编码器单圈总脉冲 * 读取周期)
// (2 * 3.141592f * 0.03f) / (4096.0f * CHASSIS_READ_TIME) 
#define OPS_ENCODER_DELTA_TO_VECTOR_SEN 0.0023f

// 编码器脉冲数转换为轮端位移 (m) 的系数
// 由速度系数推导：distance_per_pulse = (m/s per pulse) * dt
#define OPS_ENCODER_PULSE_TO_DISTANCE_M 0.000046

#define ENCODER_NUMBER motor_id < 1 || motor_id > 2


/*-----------------------------------数据结构定义-----------------------------------*/

typedef struct
{
    int16_t encoder_speed;
    int16_t wheel_speed;
    int32_t encoder_pulse;
    float wheel_distance;
} encoder_motor_t;




/*-----------------------------------外部函数声明-----------------------------------*/

extern void bsp_encoder_init(void); // 初始化编码器
extern void encoder_update_all(void); // 更新所有编码器速度
extern int16_t encoder_get_speed(uint8_t motor_id); // 获取指定编码器速度
extern int16_t wheel_get_speed(uint8_t motor_id);   // 获取指定轮端速度
extern int32_t encoder_get_position(uint8_t motor_id); // 获取累计脉冲位置
extern float wheel_get_distance(uint8_t motor_id);     // 获取轮端位移(m)
extern void encoder_reset_position(uint8_t motor_id);  // 清零指定电机位置
extern void encoder_reset_position_all(void);          // 清零所有电机位置
extern void encoder_set_position(uint8_t motor_id, int32_t position);  // 设置编码器位置(脉冲数)
extern void encoder_set_position_m(uint8_t motor_id, float position_m);  // 设置编码器位置(米)


#endif