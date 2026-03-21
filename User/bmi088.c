#include "bmi088.h"
#include "spi.h"
#include "MahonyAHRS.h"
#include "bsp_encoder.h"
#include <math.h>
#include <stdlib.h>

extern float fp32_deadline(float Value, float minValue, float maxValue);

/* 寄存器地址定义 */
#define BMI088_ACC_CHIP_ID      0x00
#define BMI088_ACC_CONF         0x40
#define BMI088_ACC_RANGE        0x41
#define BMI088_ACC_PWR_CONF     0x7C
#define BMI088_ACC_PWR_CTRL     0x7D
#define BMI088_ACC_SOFTRESET    0x7E

#define BMI088_GYRO_CHIP_ID     0x00
#define BMI088_GYRO_RANGE       0x0F
#define BMI088_GYRO_BANDWIDTH   0x10
#define BMI088_GYRO_SOFTRESET   0x14

/* 片选宏操作 */
#define ACC_CS_L()   HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_RESET)
#define ACC_CS_H()   HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_SET)
#define GYRO_CS_L()  HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, GPIO_PIN_RESET)
#define GYRO_CS_H()  HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, GPIO_PIN_SET)

// 新增：陀螺仪三轴偏移量
float gyro_offset_x = 0.0f;
float gyro_offset_y = 0.0f;
float gyro_offset_z = 0.0f;

BMI088_Data_t imu_data;

#define DEG_TO_RAD                    0.0174532925f

/* 静止识别与二次补偿参数（可按车体振动实测微调） */
#define STATIC_GYRO_TH_DPS            0.10f
#define STATIC_GYRO_TH_RAD            (STATIC_GYRO_TH_DPS * DEG_TO_RAD)
#define STATIC_ENCODER_ABS_TH         1
#define STATIC_WINDOW_COUNT           20
#define STATIC_ENCODER_SUM_TH         12

/* 渐进收敛单步：每次静止判定成立后，偏置按固定小步向当前值逼近 */
#define BIAS_STEP_DPS                 0.0010f
#define BIAS_STEP_RAD                 (BIAS_STEP_DPS * DEG_TO_RAD)

/* 震动状态判定与处理参数 */
#define VIB_MEAN_ALPHA                0.04f
#define VIB_DEV_ALPHA                 0.08f
#define VIB_DEV_TH_DPS                0.30f
#define VIB_DEV_TH_RAD                (VIB_DEV_TH_DPS * DEG_TO_RAD)
#define VIB_DC_TH_DPS                 0.15f
#define VIB_DC_TH_RAD                 (VIB_DC_TH_DPS * DEG_TO_RAD)
#define VIB_GYRO_SCALE                0.20f

/* 运动中抑漂参数：直行段在线偏置跟踪 + Z轴低通滤波 */
#define MOVING_ENCODER_SUM_TH         4
#define MOVING_BIAS_GZ_TH_DPS         0.35f
#define MOVING_BIAS_GZ_TH_RAD         (MOVING_BIAS_GZ_TH_DPS * DEG_TO_RAD)
#define MOVING_BIAS_STEP_DPS          0.00012f
#define MOVING_BIAS_STEP_RAD          (MOVING_BIAS_STEP_DPS * DEG_TO_RAD)
#define MOVING_STRAIGHT_COUNT_TH      40

#define TURN_RATE_TH_DPS              20.0f
#define TURN_RATE_TH_RAD              (TURN_RATE_TH_DPS * DEG_TO_RAD)
#define GYRO_Z_LPF_ALPHA_SLOW         0.12f
#define GYRO_Z_LPF_ALPHA_FAST         0.35f

/* 喂给 Mahony 前的 z 轴死区，抑制残余微小抖动积分 */
#define GYRO_Z_DEADZONE_DPS           0.03f
#define GYRO_Z_DEADZONE_RAD           (GYRO_Z_DEADZONE_DPS * DEG_TO_RAD)

static float clamp_step(float value, float step) {
    if (value > step) {
        return step;
    }
    if (value < -step) {
        return -step;
    }
    return value;
}

/* 内部辅助函数：写寄存器 */
static void BMI088_Write_Reg(SPI_HandleTypeDef *hspi, uint8_t is_accel, uint8_t reg, uint8_t data) {
    uint8_t tx_data[2];
    tx_data[0] = reg & 0x7F; // 写操作，最高位为0
    tx_data[1] = data;

    if (is_accel) ACC_CS_L(); else GYRO_CS_L();
    HAL_SPI_Transmit(hspi, tx_data, 2, 10);
    if (is_accel) ACC_CS_H(); else GYRO_CS_H();
}

/* 内部辅助函数：读寄存器 (包含 Accel 的 Dummy Byte 逻辑) */
static void BMI088_Read_Regs(SPI_HandleTypeDef *hspi, uint8_t is_accel, uint8_t reg, uint8_t *data, uint8_t len) {
    uint8_t tx_data = reg | 0x80; // 读操作，最高位为1
    uint8_t dummy_byte;

    if (is_accel) ACC_CS_L(); else GYRO_CS_L();

    // 1. 发送地址
    HAL_SPI_Transmit(hspi, &tx_data, 1, 10);

    // 2. 关键点：如果是加速度计，必须读一个空字节（Dummy）
    if (is_accel) {
        HAL_SPI_Receive(hspi, &dummy_byte, 1, 10);
    }

    // 3. 读取有效数据
    HAL_SPI_Receive(hspi, data, len, 10);

    if (is_accel) ACC_CS_H(); else GYRO_CS_H();
}

/**
 * @brief  初始化 BMI088
 * @return 0: 成功, 1: 失败
 */
uint8_t BMI088_Init(SPI_HandleTypeDef *hspi) {
    uint8_t chip_id = 0;

    // 1. 软件复位 (推荐)
    BMI088_Write_Reg(hspi, 1, BMI088_ACC_SOFTRESET, 0xB6);
    BMI088_Write_Reg(hspi, 0, BMI088_GYRO_SOFTRESET, 0xB6);
    HAL_Delay(50); // 复位后必须等待

    // 2. 开启加速度计电源 (必须步骤，默认是Suspend模式)
    BMI088_Write_Reg(hspi, 1, BMI088_ACC_PWR_CONF, 0x00); // Active mode
    HAL_Delay(10);
    BMI088_Write_Reg(hspi, 1, BMI088_ACC_PWR_CTRL, 0x04); // Enable ACC
    HAL_Delay(10);

    // 3. 检查 ID (Accel ID通常是 0x1E, Gyro ID 是 0x0F)
    BMI088_Read_Regs(hspi, 1, BMI088_ACC_CHIP_ID, &chip_id, 1);
    if (chip_id != 0x1E) return 1; // Accel ID 错误

    BMI088_Read_Regs(hspi, 0, BMI088_GYRO_CHIP_ID, &chip_id, 1);
    if (chip_id != 0x0F) return 2; // Gyro ID 错误

    // 4. 配置加速度计 (范围 +/- 3g, ODR 800Hz)
    // 0x00: +/- 3g (根据手册)
    BMI088_Write_Reg(hspi, 1, BMI088_ACC_RANGE, 0x00); 
    // 0xA8: ODR 800Hz, Normal BW
    BMI088_Write_Reg(hspi, 1, BMI088_ACC_CONF, 0xA8); 

    // 5. 配置陀螺仪 (范围 +/- 2000dps, ODR 2000Hz)
    // 0x00: +/- 2000 dps
    BMI088_Write_Reg(hspi, 0, BMI088_GYRO_RANGE, 0x00);
    // 0x02: ODR 2000Hz, Filter 532Hz
    BMI088_Write_Reg(hspi, 0, BMI088_GYRO_BANDWIDTH, 0x02);

    return 0; // 初始化成功
}

/**
 * @brief  读取所有数据并转换为物理量
 */
void BMI088_Read_All(SPI_HandleTypeDef *hspi, BMI088_Data_t *data) {
    uint8_t buf_acc[6];
    uint8_t buf_gyro[6];

    // --- 读取 ---
    // 加速度计数据寄存器起始地址 0x12
    BMI088_Read_Regs(hspi, 1, 0x12, buf_acc, 6);
    // 陀螺仪数据寄存器起始地址 0x02
    BMI088_Read_Regs(hspi, 0, 0x02, buf_gyro, 6);

    // --- 拼合数据 (Little Endian) ---
    data->acc_int_x = (int16_t)((buf_acc[1] << 8) | buf_acc[0]);
    data->acc_int_y = (int16_t)((buf_acc[3] << 8) | buf_acc[2]);
    data->acc_int_z = (int16_t)((buf_acc[5] << 8) | buf_acc[4]);

    data->gyro_int_x = (int16_t)((buf_gyro[1] << 8) | buf_gyro[0]);
    data->gyro_int_y = (int16_t)((buf_gyro[3] << 8) | buf_gyro[2]);
    data->gyro_int_z = (int16_t)((buf_gyro[5] << 8) | buf_gyro[4]);

    // --- 转换物理量 ---
    // Accel: +/- 3g, 10920 LSB/g (查手册) -> 1 LSB = 1/10920 g
    // 简单起见，这里直接用比例，Mahony算法会自动归一化，所以加速度计的具体单位不重要，重要的是比例
    data->acc_x = data->acc_int_x;
    data->acc_y = data->acc_int_y;
    data->acc_z = data->acc_int_z;

    // Gyro: +/- 2000 dps -> 16.384 LSB/dps
    // 必须转为 rad/s:  (Raw / 16.384) * (PI / 180)
    // 系数 = 0.001065264
    float gyro_factor = 0.001065264f;
    data->gyro_x = data->gyro_int_x * gyro_factor;
    data->gyro_y = data->gyro_int_y * gyro_factor;
    data->gyro_z = data->gyro_int_z * gyro_factor;
}

void BMI088_Data_Update(void) {
    static uint8_t static_count = 0;
    static uint16_t encoder_sum_window = 0;
    static uint8_t moving_straight_count = 0;
    static uint8_t vibration_active = 0;
    static float vib_mean_z = 0.0f;
    static float vib_dev_z = 0.0f;
    static float gyro_z_lpf = 0.0f;

    BMI088_Read_All(&hspi1, &imu_data);
		  
			// 这样静止时传入算法的值就是 0.00000 了
    float real_gx = imu_data.gyro_x - gyro_offset_x;
    float real_gy = imu_data.gyro_y - gyro_offset_y;
    float real_gz = imu_data.gyro_z - gyro_offset_z;

    int16_t enc1 = encoder_get_speed(1);
    int16_t enc2 = encoder_get_speed(2);
    uint16_t enc_sum_abs = (uint16_t)(abs(enc1) + abs(enc2));
    float abs_gz = fabsf(real_gz);
    uint8_t gyro_static = (abs_gz < STATIC_GYRO_TH_RAD) ? 1U : 0U;
    uint8_t encoder_static = ((abs(enc1) <= STATIC_ENCODER_ABS_TH) && (abs(enc2) <= STATIC_ENCODER_ABS_TH)) ? 1U : 0U;
    uint8_t moving = (enc_sum_abs >= MOVING_ENCODER_SUM_TH) ? 1U : 0U;

    if (gyro_static && encoder_static) {
        if (static_count < 255U) {
            static_count++;
        }
        if (static_count <= STATIC_WINDOW_COUNT) {
            encoder_sum_window += (uint16_t)(abs(enc1) + abs(enc2));
        }
    } else {
        static_count = 0;
        encoder_sum_window = 0;
    }

    if ((static_count >= STATIC_WINDOW_COUNT) && (encoder_sum_window <= STATIC_ENCODER_SUM_TH)) {
        gyro_offset_x += clamp_step(real_gx, BIAS_STEP_RAD);
        gyro_offset_y += clamp_step(real_gy, BIAS_STEP_RAD);
        gyro_offset_z += clamp_step(real_gz, BIAS_STEP_RAD);
    }

    // 运动直行段：慢速跟踪 z 轴零偏，抑制行进中航向累积漂移
    if (moving && (abs_gz < MOVING_BIAS_GZ_TH_RAD)) {
        if (moving_straight_count < 255U) {
            moving_straight_count++;
        }
    } else {
        moving_straight_count = 0;
    }
    if (moving_straight_count >= MOVING_STRAIGHT_COUNT_TH) {
        gyro_offset_z += clamp_step(real_gz, MOVING_BIAS_STEP_RAD);
    }

    vib_mean_z += VIB_MEAN_ALPHA * (real_gz - vib_mean_z);
    vib_dev_z += VIB_DEV_ALPHA * (fabsf(real_gz - vib_mean_z) - vib_dev_z);

    vibration_active = ((fabsf(vib_mean_z) < VIB_DC_TH_RAD) &&
                        (vib_dev_z > VIB_DEV_TH_RAD) &&
                        (encoder_static || (moving_straight_count >= MOVING_STRAIGHT_COUNT_TH))) ? 1U : 0U;

    if (vibration_active) {
        if (vib_dev_z > (2.5f * VIB_DEV_TH_RAD)) {
            real_gz = 0.0f;
        } else {
            real_gz *= VIB_GYRO_SCALE;
        }
    }

    // 自适应低通滤波：转弯时用较大 alpha 保持响应，直行/静止时用小 alpha 抑震
    {
        float lpf_alpha = (fabsf(real_gz) > TURN_RATE_TH_RAD) ? GYRO_Z_LPF_ALPHA_FAST : GYRO_Z_LPF_ALPHA_SLOW;
        gyro_z_lpf += lpf_alpha * (real_gz - gyro_z_lpf);
    }

    // 在积分前先做死区，避免很小的抖动长期累积为航向漂移
    float gyro_z_for_mahony = fp32_deadline(gyro_z_lpf, -GYRO_Z_DEADZONE_RAD, GYRO_Z_DEADZONE_RAD);

    // B. 运行 Mahony 算法
    // 注意：如果你发现角度反了，可以在这里给 gyro 加负号
    Mahony_Update(
        real_gx, real_gy, gyro_z_for_mahony,
        imu_data.acc_x, imu_data.acc_y, imu_data.acc_z
    );
}

void BMI088_Calibrate(void) {
    float sum_x = 0, sum_y = 0, sum_z = 0;
    const int sample_count = 1500; // 采样 3000 次 (约 3 秒)

    // 提示：校准期间请保持静止
    // 可以加一个 LED 快闪表示正在校准

    for (int i = 0; i < sample_count; i++) {
        BMI088_Read_All(&hspi1, &imu_data);
        sum_x += imu_data.gyro_x;
        sum_y += imu_data.gyro_y;
        sum_z += imu_data.gyro_z;
        HAL_Delay(1); // 简单延时，确保读到新数据
    }

    // 计算平均值
    gyro_offset_x = sum_x / sample_count;
    gyro_offset_y = sum_y / sample_count;
    gyro_offset_z = sum_z / sample_count;
}

/**
 * @brief  设置当前的 Yaw 轴角度
 * @param  yaw: 目标角度 (度)
 */
void BMI088_SetYaw(float yaw) {
    Mahony_SetYaw(yaw);
}

/**
 * @brief  设置当前的 Yaw 轴弧度
 * @param  yaw: 目标角度 (弧度)
 */
void BMI088_SetYawRad(float yaw) {
    Mahony_SetYawRad(yaw);
}

/**
 * @brief  读取当前的 Yaw 轴弧度
 * @return 当前 Yaw (弧度)
 */
float BMI088_GetYawRad(void) {
    EulerAngleRad_t angle;
    Mahony_GetEulerAngleRad(&angle);
    return angle.yaw;
}

void BMI088_Calibrate_Short(void) {
    float sum_x = 0, sum_y = 0, sum_z = 0;
    const int sample_count = 1500; // 采样 1000 次 (约 1 秒)

    // 记录当前的 Yaw 弧度
    EulerAngleRad_t current_angle;
    Mahony_GetEulerAngleRad(&current_angle);
    float saved_yaw = current_angle.yaw;


    // 提示：校准期间请保持静止
    // 可以加一个 LED 快闪表示正在校准

    for (int i = 0; i < sample_count; i++) {
        BMI088_Read_All(&hspi1, &imu_data);
        sum_x += imu_data.gyro_x;
        sum_y += imu_data.gyro_y;
        sum_z += imu_data.gyro_z;
        HAL_Delay(1); // 简单延时，确保读到新数据
    }

    // 计算平均值
    gyro_offset_x = sum_x / sample_count;
    gyro_offset_y = sum_y / sample_count;
    gyro_offset_z = sum_z / sample_count;

    Mahony_Init(); 
    
    Mahony_SetYawRad(saved_yaw);
}

void BMI088_Calibrate_Short_Set_Yaw(float yaw_rad) {
    float sum_x = 0, sum_y = 0, sum_z = 0;
    const int sample_count = 1500; // 采样 1000 次 (约 1 秒)

    // 记录当前的 Yaw 弧度
    EulerAngleRad_t current_angle;
    Mahony_GetEulerAngleRad(&current_angle);

    // 提示：校准期间请保持静止
    // 可以加一个 LED 快闪表示正在校准

    for (int i = 0; i < sample_count; i++) {
        BMI088_Read_All(&hspi1, &imu_data);
        sum_x += imu_data.gyro_x;
        sum_y += imu_data.gyro_y;
        sum_z += imu_data.gyro_z;
        HAL_Delay(1); // 简单延时，确保读到新数据
    }

    // 计算平均值
    gyro_offset_x = sum_x / sample_count;
    gyro_offset_y = sum_y / sample_count;
    gyro_offset_z = sum_z / sample_count;

    Mahony_Init(); 
    
    Mahony_SetYawRad(yaw_rad);
}