#include "MahonyAHRS.h"
#include <math.h>
#include "arm_math.h"

extern float invSqrt(float num);

// PID 参数 (根据振动情况可调)
#define Kp 2.0f   // 比例增益：越大收敛越快，但越怕振动
#define Ki 0.0f   // 积分增益：用于消除稳态误差 (初期建议设为0)

static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f; // 四元数
static float integralFBx = 0.0f, integralFBy = 0.0f, integralFBz = 0.0f; // 积分误差

void Mahony_Init(void) {
    q0 = 1.0f; q1 = 0.0f; q2 = 0.0f; q3 = 0.0f;
    integralFBx = 0.0f;
    integralFBy = 0.0f;
    integralFBz = 0.0f;
}

// 输入单位：Gyro(rad/s), Accel(任意单位，只要成比例)
void Mahony_Update(float gx, float gy, float gz, float ax, float ay, float az) {
    float recipNorm;
    float halfvx, halfvy, halfvz;
    float halfex, halfey, halfez;
    float qa, qb, qc;

    // 如果处于自由落体，加速度计数据无效，不修正
    if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
        // 1. 加速度归一化
        recipNorm = invSqrt(ax * ax + ay * ay + az * az);
        ax *= recipNorm; ay *= recipNorm; az *= recipNorm;

        // 2. 估计重力方向 (基于当前四元数)
        halfvx = q1 * q3 - q0 * q2;
        halfvy = q0 * q1 + q2 * q3;
        halfvz = q0 * q0 - 0.5f + q3 * q3;

        // 3. 计算误差 (叉乘)
        halfex = (ay * halfvz - az * halfvy);
        halfey = (az * halfvx - ax * halfvz);
        halfez = (ax * halfvy - ay * halfvx);

        // 4. 积分误差
        integralFBx += Ki * halfex * (1.0f / SAMPLE_FREQ);
        integralFBy += Ki * halfey * (1.0f / SAMPLE_FREQ);
        integralFBz += Ki * halfez * (1.0f / SAMPLE_FREQ);
        gx += integralFBx; gy += integralFBy; gz += integralFBz;

        // 5. 比例误差
        gx += Kp * halfex; gy += Kp * halfey; gz += Kp * halfez;
    }

    // 6. 四元数积分
    gx *= (0.5f * (1.0f / SAMPLE_FREQ));
    gy *= (0.5f * (1.0f / SAMPLE_FREQ));
    gz *= (0.5f * (1.0f / SAMPLE_FREQ));
    
    qa = q0; qb = q1; qc = q2;
    q0 += (-qb * gx - qc * gy - q3 * gz);
    q1 += (qa * gx + qc * gz - q3 * gy);
    q2 += (qa * gy - qb * gz + q3 * gx);
    q3 += (qa * gz + qb * gy - qc * gx);

    // 7. 四元数归一化
    recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= recipNorm; q1 *= recipNorm; q2 *= recipNorm; q3 *= recipNorm;
}

/**
 * @brief  手动设置 Yaw 轴角度，同时保持当前的 Roll 和 Pitch 不变
 * @param  yaw: 目标 Yaw 角度 (度)
 */
void Mahony_SetYaw(float yaw) {
    float roll, pitch;
    
    // 1. 获取当前 Roll 和 Pitch (弧度)
    // 根据 Mahony_GetEulerAngle 中的公式逆推/复用
    pitch = asinf(-2.0f * (q1 * q3 - q0 * q2));
    roll  = atan2f(2.0f * (q0 * q1 + q2 * q3), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3);
    
    // 2. 将目标 Yaw 转为弧度
    float yaw_rad = yaw * 0.0174532925f; // PI / 180
    
    // 3. 欧拉角转四元数 (ZYX 顺序)
    float cy = arm_cos_f32(yaw_rad * 0.5f);
    float sy = arm_sin_f32(yaw_rad * 0.5f);
    float cp = arm_cos_f32(pitch * 0.5f);
    float sp = arm_sin_f32(pitch * 0.5f);
    float cr = arm_cos_f32(roll * 0.5f);
    float sr = arm_sin_f32(roll * 0.5f);

    q0 = cr * cp * cy + sr * sp * sy;
    q1 = sr * cp * cy - cr * sp * sy;
    q2 = cr * sp * cy + sr * cp * sy;
    q3 = cr * cp * sy - sr * sp * cy;
}
/**
 * @brief  手动设置 Yaw 轴角度，单位为弧度，同时保持当前的 Roll 和 Pitch 不变
 * @param  yaw: 目标 Yaw 角度 (弧度)
 */
void Mahony_SetYawRad(float yaw) {
    float roll, pitch;
    
    // 1. 获取当前 Roll 和 Pitch (弧度)
    // 根据 Mahony_GetEulerAngle 中的公式逆推/复用
    pitch = asinf(-2.0f * (q1 * q3 - q0 * q2));
    roll  = atan2f(2.0f * (q0 * q1 + q2 * q3), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3);
    
    // 2. 目标 Yaw 已经是弧度，无需转换
    float yaw_rad = yaw;
    
    // 3. 欧拉角转四元数 (ZYX 顺序)
    float cy = arm_cos_f32(yaw_rad * 0.5f);
    float sy = arm_sin_f32(yaw_rad * 0.5f);
    float cp = arm_cos_f32(pitch * 0.5f);
    float sp = arm_sin_f32(pitch * 0.5f);
    float cr = arm_cos_f32(roll * 0.5f);
    float sr = arm_sin_f32(roll * 0.5f);

    q0 = cr * cp * cy + sr * sp * sy;
    q1 = sr * cp * cy - cr * sp * sy;
    q2 = cr * sp * cy + sr * cp * sy;
    q3 = cr * cp * sy - sr * sp * cy;
}


void Mahony_GetEulerAngleRad(EulerAngleRad_t *angle) {
    angle->yaw   = atan2f(2.0f * (q1 * q2 + q0 * q3), q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3);
    angle->pitch = asinf(-2.0f * (q1 * q3 - q0 * q2));
    angle->roll  = atan2f(2.0f * (q0 * q1 + q2 * q3), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3);
}

void Mahony_GetEulerAngle(EulerAngle_t *angle) {
    // 转换为度
    // 欧拉角顺序 Z-Y-X (Yaw-Pitch-Roll)
    // 注意：这里的公式取决于你的芯片安装方向，如果不准可能需要调整XYZ
    
    angle->yaw   = atan2f(2.0f * (q1 * q2 + q0 * q3), q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3) * 57.29578f;
    angle->pitch = asinf(-2.0f * (q1 * q3 - q0 * q2)) * 57.29578f;
    angle->roll  = atan2f(2.0f * (q0 * q1 + q2 * q3), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) * 57.29578f;
}