#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H

#include <stdint.h>


extern void BSP_CAN_Send_Msg(uint32_t std_id, uint8_t *data); // 发送接口
extern void can_receive_set_odom(uint8_t *data); // 接收数据并设置里程计




#endif /* CAN_RECEIVE_H */