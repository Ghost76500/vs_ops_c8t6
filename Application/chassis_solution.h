#ifndef CHASSIS_SOLUTION_H
#define CHASSIS_SOLUTION_H

#include <stdint.h>
#include "bsp_encoder.h"

/*-----------------------------------宏定义-----------------------------------*/

// 编码轮相对于底盘中心的安装位置 (单位: m)
// 底盘坐标系: 前进方向为Y轴正方向，Y轴编码器使用TIM3，X轴编码器使用TIM2，右边为X轴正方向

#define ENCODER_X_POS_X  0.0f    // X轴编码轮的X坐标 (m)
#define ENCODER_X_POS_Y  -0.03028f    // X轴编码轮的Y坐标 (m)

// Y轴编码轮 (测量Y方向位移) 安装位置
// 距离Y轴 -52.11mm, 距离X轴 +12.275mm
#define ENCODER_Y_POS_X  0.0f    // Y轴编码轮的X坐标 (m)

#define ENCODER_Y_POS_Y  -0.03672f   // Y轴编码轮的Y坐标 (m)

#define CHASSIS_POS_X  0.0035f    // 车体中心相对里程计中心的X坐标 (m)
#define CHASSIS_POS_Y  -0.01122f    // 车体中心相对里程计中心的Y坐标 (m)


/*-----------------------------------数据结构定义-----------------------------------*/

/**
 * @brief 底盘位姿结构体 (世界坐标系)
 */
typedef struct
{
    // 世界坐标系下的位置 (单位: m)
    float world_x;       // X方向位移 (右为正)
    float world_y;       // Y方向位移 (前为正)
    
    // 机体坐标系下的增量 (单位: m)
    float delta_x_body;  // 机体X方向增量
    float delta_y_body;  // 机体Y方向增量
    
    // 航向角 (单位: rad)
    float yaw;           // 当前航向角
    float last_yaw;      // 上一次航向角
    float delta_yaw;     // 航向角增量
    
    // 编码器累计值缓存
    float last_encoder_x;  // 上一次X轴编码器读数 (m)
    float last_encoder_y;  // 上一次Y轴编码器读数 (m)
    
} chassis_pose_t;


/*-----------------------------------外部函数声明-----------------------------------*/

/**
 * @brief  初始化底盘解算模块
 */
extern void chassis_solution_init(void);

/**
 * @brief  更新底盘位姿 (需周期性调用)
 */
extern void chassis_solution_update(void);

/**
 * @brief  获取底盘位姿数据指针
 * @return 底盘位姿结构体指针
 */
extern chassis_pose_t* chassis_get_pose(void);

/**
 * @brief  重置底盘位姿 (将当前位置设为原点)
 */
extern void chassis_pose_reset(void);

/**
 * @brief  设置底盘位置
 * @param  x: X方向位置 (m)
 * @param  y: Y方向位置 (m)
 */
extern void chassis_set_position(float x, float y);

/**
 * @brief  通过软件偏置设置当前航向角参考值 (rad)
 * @param  yaw: 目标航向角
 */
extern void chassis_set_yaw(float yaw);

/**
 * @brief  同步底盘解算参考量，不改变世界坐标
 */
extern void chassis_sync_reference(void);

/**
 * @brief  获取世界坐标系X位置 (m)
 */
extern float chassis_get_world_x(void);

/**
 * @brief  获取世界坐标系Y位置 (m)
 */
extern float chassis_get_world_y(void);

/**
 * @brief  获取当前航向角 (rad)
 */
extern float chassis_get_yaw(void);

/**
 * @brief  周期调用底盘解算更新 (在主循环中调用)
 */
extern void chassis_solution_periodic_update(void);


#endif