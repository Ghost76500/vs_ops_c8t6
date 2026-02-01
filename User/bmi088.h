#ifndef __BMI088_H__
#define __BMI088_H__

#include "main.h"

/* ------------------------------------------------------------
 * 用户配置区 根据stm32cubemx中配置修改
 * ------------------------------------------------------------ */
#define ACC_CS_GPIO_Port   CS_ACC_GPIO_Port
#define ACC_CS_Pin         CS_ACC_Pin
#define GYRO_CS_GPIO_Port  CS_GYRO_GPIO_Port
#define GYRO_CS_Pin        CS_GYRO_Pin

/* ------------------------------------------------------------
 * BMI088 核心数据结构
 * ------------------------------------------------------------ */
typedef struct {
    // 原始整数数据 (用于调试)
    int16_t acc_int_x;
    int16_t acc_int_y;
    int16_t acc_int_z;
    int16_t gyro_int_x;
    int16_t gyro_int_y;
    int16_t gyro_int_z;

    // 转换后的物理量
    float acc_x;    // m/s^2
    float acc_y;    // m/s^2
    float acc_z;    // m/s^2
    
    float gyro_x;   // rad/s (注意：Mahony算法必须要弧度)
    float gyro_y;   // rad/s
    float gyro_z;   // rad/s
    
    float temp;     // 温度 (摄氏度)
} BMI088_Data_t;

/* ------------------------------------------------------------
 * 函数声明
 * ------------------------------------------------------------ */
extern uint8_t BMI088_Init(SPI_HandleTypeDef *hspi); // 初始化成功返回0
extern void BMI088_Read_All(SPI_HandleTypeDef *hspi, BMI088_Data_t *data);
extern void BMI088_Calibrate(void);
extern void BMI088_Calibrate_Short(void);
extern void BMI088_Calibrate_Short_Set_Yaw(float yaw_rad);
extern void BMI088_Data_Update(void);
extern void BMI088_SetYaw(float yaw);
extern void BMI088_SetYawRad(float yaw);
extern float BMI088_GetYawRad(void);

 

	
#endif /* __BMI088_H__ */