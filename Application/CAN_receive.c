#include "CAN_receive.h"
#include "bsp_can.h"
#include "bsp_led.h"
#include "stm32f1xx_hal_gpio.h"
#include "bsp_encoder.h"
#include "MahonyAHRS.h"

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

    // --- 在这里处理你的业务逻辑 ---
      
    // 比如：判断 ID 是不是 0x123
    if (RxHeader.StdId == 0x201) 
    {
        bsp_led_toggle(CORE_TWO);

        // 处理数据 RxData
        // 数据是8字节，根据实际协议解析
        // 复制数据到本地变量
        uint8_t received_data[8];
        for(int i=0; i<8; i++)
        {
            received_data[i] = RxData[i];
        }
        // 这里可以添加对 received_data 的处理逻辑
        if (received_data[0] == 0xAA) 
        { // 清零所有编码器位置
            encoder_reset_position_all();
        } 
        else if (received_data[0] == 0xAB) 
        { // 设定陀螺仪弧度,校准小车朝向
            float yaw_rad = (float)( (int16_t)(received_data[1] << 8 | received_data[2]) ) / 10000.0f; // 转换为浮点弧度
            Mahony_SetYawRad(yaw_rad); // 设置陀螺仪yaw
        
        } 
        else if (received_data[0] == 0xAC)
        { // 设定编码器位置,作为目标位置
            float pos_y = (received_data[1] << 8 | received_data[2]) / 1000.0f; // 转换为米
            encoder_set_position_m(1, pos_y); // 设置编码器1位置
            float pos_x = (received_data[3] << 8 | received_data[4]) / 1000.0f; // 转换为米
            encoder_set_position_m(2, pos_x); // 设置编码器2位置

        } else if (received_data[0] == 0xAD) 
        { // 其他命令
           
        }


    }
    
}

