#ifndef __MAHONY_AHRS_H__
#define __MAHONY_AHRS_H__

typedef struct {
    float roll;  // 横滚 (度)
    float pitch; // 俯仰 (度)
    float yaw;   // 航向 (度)
} EulerAngle_t;

typedef struct {
    float roll;  // 横滚 (弧度)
    float pitch; // 俯仰 (弧度)
    float yaw;   // 航向 (弧度)
} EulerAngleRad_t;

// 更新频率，必须与你的定时器调用频率一致！(例如 1000Hz)
#define SAMPLE_FREQ  500.0f 

void Mahony_Init(void);
void Mahony_Update(float gx, float gy, float gz, float ax, float ay, float az);
void Mahony_GetEulerAngleRad(EulerAngleRad_t *angle);
void Mahony_GetEulerAngle(EulerAngle_t *angle);
void Mahony_SetYaw(float yaw);
void Mahony_SetYawRad(float yaw);

#endif