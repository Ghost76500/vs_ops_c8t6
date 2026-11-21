#include "chassis_solution.h"
#include "arm_math.h"
#include "cycle_task.h"

/*-----------------------------------私有变量-----------------------------------*/

static chassis_pose_t chassis_pose;
static float chassis_yaw_offset = 0.0f;

static float chassis_wrap_yaw(float yaw)
{
    const float pi = 3.14159265f;
    const float two_pi = 2.0f * pi;

    while (yaw > pi)
    {
        yaw -= two_pi;
    }

    while (yaw <= -pi)
    {
        yaw += two_pi;
    }

    return yaw;
}

static float chassis_get_corrected_yaw(void)
{
    return chassis_wrap_yaw(rx_yaw_rad + chassis_yaw_offset);
}

/*-----------------------------------函数实现-----------------------------------*/

/**
 * @brief  初始化底盘解算模块
 */
void chassis_solution_init(void)
{
    // 清零位姿数据
    chassis_pose.world_x = 0.0f;
    chassis_pose.world_y = 0.0f;
    chassis_pose.delta_x_body = 0.0f;
    chassis_pose.delta_y_body = 0.0f;
    chassis_pose.yaw = 0.0f;
    chassis_pose.last_yaw = 0.0f;
    chassis_pose.delta_yaw = 0.0f;
    chassis_pose.last_encoder_x = 0.0f;
    chassis_pose.last_encoder_y = 0.0f;
    chassis_yaw_offset = 0.0f;
    
    // 重置编码器位置
    encoder_reset_position_all();
}

/**
 * @brief  更新底盘位姿 (需周期性调用)
 * @note   调用频率应与编码器更新频率一致 (CHASSIS_READ_FREQUENCE)
 * 
 * 解算原理:
 * 1. 编码轮不在底盘中心，旋转时会产生额外位移
 * 2. 需要补偿旋转产生的编码器读数变化
 * 3. 将机体坐标系下的位移转换到世界坐标系
 * 
 * 坐标系定义:
 * - 机体坐标系: 前进方向为Y轴正，右边为X轴正
 * - 世界坐标系: 初始朝向为Y轴正，右边为X轴正
 */
void chassis_solution_update(void)
{
    //EulerAngleRad_t euler_rad;
    
    // 1. 获取当前陀螺仪航向角 (弧度)
    //Mahony_GetEulerAngleRad(&euler_rad);
    chassis_pose.yaw = chassis_get_corrected_yaw();
    
    // 2. 计算航向角增量
    chassis_pose.delta_yaw = chassis_pose.yaw - chassis_pose.last_yaw;
    
    // 处理角度跨越 ±π 的情况
    if (chassis_pose.delta_yaw > 3.14159265f)
    {
        chassis_pose.delta_yaw -= 2.0f * 3.14159265f;
    }
    else if (chassis_pose.delta_yaw < -3.14159265f)
    {
        chassis_pose.delta_yaw += 2.0f * 3.14159265f;
    }
    
    // 3. 获取编码器当前读数 (m)
    // 编码器1: X轴编码轮 (测量机体X方向位移)
    // 编码器2: Y轴编码轮 (测量机体Y方向位移)
    float encoder_x_now = wheel_get_distance(1);  // X轴编码轮读数
    float encoder_y_now = wheel_get_distance(2);  // Y轴编码轮读数
    
    // 4. 计算编码器增量，反了就在这里增减符号
    float delta_encoder_x = -(encoder_x_now - chassis_pose.last_encoder_x);
    float delta_encoder_y = -(encoder_y_now - chassis_pose.last_encoder_y);
    
    // 5. 补偿旋转对编码器读数的影响
    // 当底盘旋转时，偏离中心的编码轮会产生额外位移
    // 编码轮绕底盘中心旋转产生的弧长 = 半径 × 角度
    // X轴编码轮: 其Y坐标决定旋转时X方向的补偿量
    // Y轴编码轮: 其X坐标决定旋转时Y方向的补偿量
    
    // X轴编码轮的旋转补偿 (编码轮位于Y=-37.39mm处)
    // 旋转时，编码轮沿X方向的移动量 = -ENCODER_X_POS_Y * delta_yaw
    float rotation_comp_x = -ENCODER_X_POS_Y * chassis_pose.delta_yaw;
    
    // Y轴编码轮的旋转补偿 (编码轮位于X=-52.11mm处)
    // 旋转时，编码轮沿Y方向的移动量 = ENCODER_Y_POS_X * delta_yaw
    float rotation_comp_y = ENCODER_Y_POS_X * chassis_pose.delta_yaw;
    
    // 6. 计算机体坐标系下的真实位移增量
    // 真实位移 = 编码器读数 - 旋转补偿
    chassis_pose.delta_x_body = delta_encoder_x - rotation_comp_x;
    chassis_pose.delta_y_body = delta_encoder_y - rotation_comp_y;

    // 将里程计中心的位移换算到车体中心
    chassis_pose.delta_x_body -= CHASSIS_POS_Y * chassis_pose.delta_yaw;
    chassis_pose.delta_y_body += CHASSIS_POS_X * chassis_pose.delta_yaw;
    
    // 7. 将机体坐标系下的位移转换到世界坐标系
    // 使用中点角度进行坐标转换，提高精度
    float mid_yaw = chassis_pose.last_yaw + chassis_pose.delta_yaw * 0.5f;
    float cos_yaw = arm_cos_f32(mid_yaw);
    float sin_yaw = arm_sin_f32(mid_yaw);
    
    // 旋转矩阵变换: 机体坐标 -> 世界坐标
    // | world_x |   | cos(θ)  -sin(θ) |   | body_x |
    // | world_y | = | sin(θ)   cos(θ) | × | body_y |
    float delta_world_x = cos_yaw * chassis_pose.delta_x_body - sin_yaw * chassis_pose.delta_y_body;
    float delta_world_y = sin_yaw * chassis_pose.delta_x_body + cos_yaw * chassis_pose.delta_y_body;
    
    // 8. 累加世界坐标系位置
    chassis_pose.world_x += delta_world_x;
    chassis_pose.world_y += delta_world_y;
    
    // 9. 更新缓存值
    chassis_pose.last_yaw = chassis_pose.yaw;
    chassis_pose.last_encoder_x = encoder_x_now;
    chassis_pose.last_encoder_y = encoder_y_now;
}

/**
 * @brief  获取底盘位姿数据指针
 * @return 底盘位姿结构体指针
 */
chassis_pose_t* chassis_get_pose(void)
{
    return &chassis_pose;
}

/**
 * @brief  重置底盘位姿 (将当前位置设为原点)
 */
void chassis_pose_reset(void)
{
    //EulerAngleRad_t euler_rad;
    //Mahony_GetEulerAngleRad(&euler_rad);
    
    chassis_pose.world_x = 0.0f;
    chassis_pose.world_y = 0.0f;
    chassis_pose.delta_x_body = 0.0f;
    chassis_pose.delta_y_body = 0.0f;
    chassis_pose.yaw = chassis_get_corrected_yaw();
    chassis_pose.last_yaw = chassis_pose.yaw;
    chassis_pose.delta_yaw = 0.0f;
    chassis_pose.last_encoder_x = wheel_get_distance(1);
    chassis_pose.last_encoder_y = wheel_get_distance(2);
}

/**
 * @brief  设置底盘位置
 * @param  x: X方向位置 (m)
 * @param  y: Y方向位置 (m)
 */
void chassis_set_position(float x, float y)
{
    chassis_pose.world_x = x;
    chassis_pose.world_y = y;
}

/**
 * @brief  设置当前航向角参考值
 * @param  yaw: 目标航向角 (rad)
 */
void chassis_set_yaw(float yaw)
{
    float target_yaw = chassis_wrap_yaw(yaw);

    chassis_yaw_offset = chassis_wrap_yaw(target_yaw - rx_yaw_rad);
    chassis_sync_reference();
}

/**
 * @brief  同步姿态和编码器参考值，不改变世界坐标
 */
void chassis_sync_reference(void)
{
    chassis_pose.yaw = chassis_get_corrected_yaw();
    chassis_pose.last_yaw = chassis_pose.yaw;
    chassis_pose.delta_yaw = 0.0f;
    chassis_pose.delta_x_body = 0.0f;
    chassis_pose.delta_y_body = 0.0f;
    chassis_pose.last_encoder_x = wheel_get_distance(1);
    chassis_pose.last_encoder_y = wheel_get_distance(2);
}

/**
 * @brief  获取世界坐标系X位置 (m)
 */
float chassis_get_world_x(void)
{
    return chassis_pose.world_x;
}

/**
 * @brief  获取世界坐标系Y位置 (m)
 */
float chassis_get_world_y(void)
{
    return chassis_pose.world_y;
}

/**
 * @brief  获取当前航向角 (rad)
 */
float chassis_get_yaw(void)
{
    return chassis_get_corrected_yaw();
}

/**
 * @brief  周期调用chassis_solution_update();
 * @note   测量方法: 用示波器探针接 PA2 (GND 接板子 GND)
 *         函数执行期间 PA2 拉高, 结束后拉低, 高电平脉宽即为耗时
 */
void chassis_solution_periodic_update(void)
{
    if (chassis_solution_update_flag)
    {
        chassis_solution_update_flag = 0; // 清除标志位

        //GPIOA->BSRR = GPIO_PIN_2;     // PA2 拉高 —— 开始计时
        chassis_solution_update();
        //GPIOA->BRR  = GPIO_PIN_2;     // PA2 拉低 —— 结束计时
    }
}