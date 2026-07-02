#include "CAN_transmit.h"
#include "bmi088.h"
#include "MahonyAHRS.h"
#include "CAN_receive.h"
#include "cycle_task.h"
#include "bsp_encoder.h"
#include "chassis_solution.h"

void ops_send_data(void)
{
    //chassis_state_t chassis_state = {0};
    uint8_t send_data[8];

    // 获取欧拉角，写入结构体
    //Mahony_GetEulerAngleRad(&chassis_state.angle_rad);

    // 通过结构体访问 yaw：chassis_state.angle_rad.yaw
    // 将yaw弧度转换为int16_t类型，假设范围是-3.14159到3.14159弧度
    //int16_t yaw_int = (int16_t)(chassis_state.angle_rad.yaw * 10000); // 放大10000倍以保留四位小数
    int16_t yaw_int = (int16_t)(chassis_get_yaw() * 10000); // 放大10000倍以保留四位小数

    //int16_t distance_y = (wheel_get_distance(1) * 1000);  // 转换为毫米
    //int16_t distance_x = (wheel_get_distance(2) * 1000); //
    int16_t distance_y = (int16_t)(chassis_get_world_y() * 1000);  // 转换为毫米
    int16_t distance_x = (int16_t)(chassis_get_world_x() * 1000); // 转换为毫米

    // 准备CAN数据
    send_data[0] = (uint8_t)((yaw_int >> 8) & 0xFF); // 高字节
    send_data[1] = (uint8_t)(yaw_int & 0xFF);        // 低字节
    send_data[2] = (uint8_t)((distance_y >> 8) & 0xFF); // 高字节
    send_data[3] = (uint8_t)(distance_y & 0xFF);        // 低字节
    send_data[4] = (uint8_t)((distance_x >> 8) & 0xFF); // 高字节
    send_data[5] = (uint8_t)(distance_x & 0xFF);        // 低字节

    // 其他字节可以根据需要填充，这里暂时填0
    for (int i = 6; i < 8; i++)
    {
            send_data[i] = 0;
    }

    // 通过CAN发送数据，目标ID是0x100，主控板
    BSP_CAN_Send_Msg(0x200, send_data);
    
}

void ops_send_data_t(void)
{
    if (ops_send_data_flag)
    {
        ops_send_data_flag = 0; // 清除标志位
        ops_send_data();
    }
}

