#include "test_task.h"
#include "bmi088.h"
#include "MahonyAHRS.h"
#include "CAN_receive.h"
#include "cycle_task.h"

// 获取yaw轴并通过can发送
void Test_Task(void)
{
    if (bmi088_data_send_flag) {
    bmi088_data_send_flag = 0; // 清除标志位
    
    EulerAngleRad_t car_angle;
    uint8_t send_data[8];

    // 获取欧拉角
    Mahony_GetEulerAngleRad(&car_angle);

    // 将yaw弧度转换为int16_t类型，假设范围是-3.14159到3.14159弧度
    int16_t yaw_int = (int16_t)(car_angle.yaw * 10000); // 放大10000倍以保留四位小数

    // 准备CAN数据
    send_data[0] = (uint8_t)((yaw_int >> 8) & 0xFF); // 高字节
    send_data[1] = (uint8_t)(yaw_int & 0xFF);        // 低字节
    // 其他字节可以根据需要填充，这里暂时填0
    for (int i = 2; i < 8; i++) {
        send_data[i] = 0;
    }

    // 通过CAN发送数据，目标ID是0x100，主控板
    BSP_CAN_Send_Msg(0x200, send_data);
    }
    
    
}