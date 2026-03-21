#ifndef OPS_COMMAND_H
#define OPS_COMMAND_H

#include <stdint.h>

/*
 * 底盘控制 CAN 数据帧协议 (标准帧, ID = 0x201, DLC = 8)
 * Byte0: 帧头 0xA5
 * Byte1: 控制标志位
 *        bit0 = 设置绝对坐标 X/Y
 *        bit1 = 坐标清零
 *        bit2 = 设置绝对 yaw
 *        bit3 = yaw 清零
 *        bit4 = 编码器计数清零
 * Byte2~3: target_x, int16, 单位 mm, 大端
 * Byte4~5: target_y, int16, 单位 mm, 大端
 * Byte6~7: target_yaw, int16, 单位 1e-4 rad, 大端
 */

#define OPS_COMMAND_CAN_STD_ID          0x201U
#define OPS_COMMAND_FRAME_HEADER        0xA5U
#define OPS_COMMAND_FRAME_LENGTH        8U

typedef enum
{
	OPS_COMMAND_FLAG_SET_POSITION  = (1U << 0),
	OPS_COMMAND_FLAG_RESET_POSITION = (1U << 1),
	OPS_COMMAND_FLAG_SET_YAW       = (1U << 2),
	OPS_COMMAND_FLAG_RESET_YAW     = (1U << 3),
	OPS_COMMAND_FLAG_RESET_ENCODER = (1U << 4),
} ops_command_flag_t;

typedef struct
{
	uint8_t flags;
	float target_x_m;
	float target_y_m;
	float target_yaw_rad;
} ops_command_t;

extern void ops_command_pack_frame(uint8_t tx_data[OPS_COMMAND_FRAME_LENGTH],
								   uint8_t flags,
								   float target_x_m,
								   float target_y_m,
								   float target_yaw_rad);

extern uint8_t ops_command_unpack_frame(const uint8_t rx_data[OPS_COMMAND_FRAME_LENGTH],
										ops_command_t *command);

extern void ops_command_can_rx_isr(uint32_t std_id,
								   uint8_t ide,
								   uint8_t rtr,
								   uint8_t dlc,
								   const uint8_t rx_data[OPS_COMMAND_FRAME_LENGTH]);

extern void ops_command_process(void);

#endif