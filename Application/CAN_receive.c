#include "CAN_receive.h"
#include "bsp_can.h"
#include "ops_command.h"
#include "chassis_solution.h"
#include "main.h"

extern CAN_HandleTypeDef hcan;
// 发送配置结构体（发送时的快递单）
CAN_TxHeaderTypeDef TxHeader;
// 接收配置结构体（接收到的快递单详情）
CAN_RxHeaderTypeDef RxHeader;

// 发送和接收数据缓存
uint8_t TxData[8];
uint8_t RxData[8];

// 发送邮箱句柄（硬件用来存待发送消息的地方，系统会自动分配）
uint32_t TxMailbox;


/**
 * @brief  对外提供的发送接口
 * @param  std_id: 目标设备的ID (比如 0x201)
 * @param  data:   要发送的数据指针 (8字节)
 */
void BSP_CAN_Send_Msg(uint32_t std_id, uint8_t *data)
{
    // 1. 现场配置 Header (因为每次发送对象可能不同)
    TxHeader.StdId = std_id;        // 填入 ID
    TxHeader.ExtId = 0x00;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.IDE = CAN_ID_STD;
    TxHeader.DLC = 8;
    TxHeader.TransmitGlobalTime = DISABLE;

    // 2. 拷贝数据到发送缓存 TxData
    // (为了安全，不要直接用外部指针，而是复制到自己的 TxData 数组里)
    for(int i=0; i<8; i++)
    {
        TxData[i] = data[i];
    }

    // 3. 发送
    // 注意：这里要用 hcan (看你第18行extern的是 hcan 还是 hcan1，要保持一致)
    if (HAL_CAN_AddTxMessage(&hcan, &TxHeader, TxData, &TxMailbox) != HAL_OK)
    {
        // 这里可以加错误处理
        HAL_GPIO_TogglePin(GPIOA,GPIO_PIN_0);
    } 
}

// CAN 接收中断回调函数
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    // 从 FIFO0 读取数据
    // 参数：CAN句柄, FIFO号, 接收头指针(存ID等信息), 数据缓存指针
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxHeader, RxData);

    /*
    ops_command_can_rx_isr(RxHeader.StdId,
                           RxHeader.IDE,
                           RxHeader.RTR,
                           RxHeader.DLC,
                           RxData);
    */                   
   
    // 根据特定ID解析数据包并设定里程计
    if (RxHeader.StdId == 0x200) // TODO: 请在此处修改为你实际接收数据的 CAN ID
    {
        can_receive_set_odom(RxData);
    }
}

/**
 * @brief  解析CAN数据设置底盘位姿
 * @param  data: 接收到的数据指针
 */
void can_receive_set_odom(uint8_t *data)
{
    int16_t x_position = (int16_t)((data[0] << 8) | data[1]);
    int16_t y_position = (int16_t)((data[2] << 8) | data[3]);
    int16_t yaw_position = (int16_t)((data[4] << 8) | data[5]);

    float x = (float)x_position * 0.001f;
    float y = (float)y_position * 0.001f;
    float yaw = (float)yaw_position   * 0.001f;

    chassis_set_position(x, y);
    if (yaw > 5 || yaw < -5) {
        return;
    }   

    // 当主控发出0指令时，说明不用设置航向角，保持原来的航向角
    if (yaw != 0) {
        chassis_set_yaw(yaw);
    }
}

