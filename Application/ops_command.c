#include "ops_command.h"
#include "chassis_solution.h"
#include "bsp_encoder.h"
#include "bsp_led.h"
#include "main.h"

static volatile uint8_t pending_frame_valid = 0;
static volatile uint8_t pending_frame[OPS_COMMAND_FRAME_LENGTH] = {0};

static int16_t ops_command_bytes_to_i16(uint8_t high_byte, uint8_t low_byte)
{
	return (int16_t)(((uint16_t)high_byte << 8) | (uint16_t)low_byte);
}

static int16_t ops_command_clamp_i16(int32_t value)
{
	if (value > 32767)
	{
		return 32767;
	}

	if (value < -32768)
	{
		return -32768;
	}

	return (int16_t)value;
}

static int16_t ops_command_meter_to_mm(float value_m)
{
	float scaled_value = value_m * 1000.0f;
	int32_t rounded_value = (scaled_value >= 0.0f) ?
		(int32_t)(scaled_value + 0.5f) :
		(int32_t)(scaled_value - 0.5f);

	return ops_command_clamp_i16(rounded_value);
}

static int16_t ops_command_yaw_to_1e4(float yaw_rad)
{
	float scaled_value = yaw_rad * 10000.0f;
	int32_t rounded_value = (scaled_value >= 0.0f) ?
		(int32_t)(scaled_value + 0.5f) :
		(int32_t)(scaled_value - 0.5f);

	return ops_command_clamp_i16(rounded_value);
}

static void ops_command_i16_to_bytes(int16_t value, uint8_t *high_byte, uint8_t *low_byte)
{
	*high_byte = (uint8_t)(((uint16_t)value >> 8) & 0xFFU);
	*low_byte = (uint8_t)((uint16_t)value & 0xFFU);
}

static void ops_command_execute(const ops_command_t *command)
{
	if ((command->flags & OPS_COMMAND_FLAG_RESET_POSITION) != 0U)
	{
		chassis_pose_reset();
	}

	if ((command->flags & OPS_COMMAND_FLAG_RESET_ENCODER) != 0U)
	{
		encoder_reset_position_all();
		chassis_sync_reference();
	}

	if ((command->flags & OPS_COMMAND_FLAG_RESET_YAW) != 0U)
	{
		chassis_set_yaw(0.0f);
	}

	if ((command->flags & OPS_COMMAND_FLAG_SET_POSITION) != 0U)
	{
		chassis_set_position(command->target_x_m, command->target_y_m);
	}

	if ((command->flags & OPS_COMMAND_FLAG_SET_YAW) != 0U)
	{
		chassis_set_yaw(command->target_yaw_rad);
	}
}

void ops_command_pack_frame(uint8_t tx_data[OPS_COMMAND_FRAME_LENGTH],
							uint8_t flags,
							float target_x_m,
							float target_y_m,
							float target_yaw_rad)
{
	int16_t target_x_mm = ops_command_meter_to_mm(target_x_m);
	int16_t target_y_mm = ops_command_meter_to_mm(target_y_m);
	int16_t target_yaw_1e4 = ops_command_yaw_to_1e4(target_yaw_rad);

	tx_data[0] = OPS_COMMAND_FRAME_HEADER;
	tx_data[1] = flags;
	ops_command_i16_to_bytes(target_x_mm, &tx_data[2], &tx_data[3]);
	ops_command_i16_to_bytes(target_y_mm, &tx_data[4], &tx_data[5]);
	ops_command_i16_to_bytes(target_yaw_1e4, &tx_data[6], &tx_data[7]);
}

uint8_t ops_command_unpack_frame(const uint8_t rx_data[OPS_COMMAND_FRAME_LENGTH],
								 ops_command_t *command)
{
	int16_t target_x_mm;
	int16_t target_y_mm;
	int16_t target_yaw_1e4;

	if ((rx_data == 0) || (command == 0))
	{
		return 0U;
	}

	if (rx_data[0] != OPS_COMMAND_FRAME_HEADER)
	{
		return 0U;
	}

	target_x_mm = ops_command_bytes_to_i16(rx_data[2], rx_data[3]);
	target_y_mm = ops_command_bytes_to_i16(rx_data[4], rx_data[5]);
	target_yaw_1e4 = ops_command_bytes_to_i16(rx_data[6], rx_data[7]);

	command->flags = rx_data[1];
	command->target_x_m = (float)target_x_mm / 1000.0f;
	command->target_y_m = (float)target_y_mm / 1000.0f;
	command->target_yaw_rad = (float)target_yaw_1e4 / 10000.0f;

	return 1U;
}

void ops_command_can_rx_isr(uint32_t std_id,
							uint8_t ide,
							uint8_t rtr,
							uint8_t dlc,
							const uint8_t rx_data[OPS_COMMAND_FRAME_LENGTH])
{
	uint8_t index;

	if (rx_data == 0)
	{
		return;
	}

	if (std_id != OPS_COMMAND_CAN_STD_ID)
	{
		return;
	}

	if (ide != CAN_ID_STD)
	{
		return;
	}

	if (rtr != CAN_RTR_DATA)
	{
		return;
	}

	if (dlc != OPS_COMMAND_FRAME_LENGTH)
	{
		return;
	}

	if (rx_data[0] != OPS_COMMAND_FRAME_HEADER)
	{
		return;
	}

	for (index = 0; index < OPS_COMMAND_FRAME_LENGTH; index++)
	{
		pending_frame[index] = rx_data[index];
	}

	bsp_led_toggle(CORE_TWO);
	pending_frame_valid = 1U;
}

void ops_command_process(void)
{
	uint8_t local_frame[OPS_COMMAND_FRAME_LENGTH];
	uint8_t index;
	ops_command_t command;

	if (pending_frame_valid == 0U)
	{
		return;
	}

	__disable_irq();
	for (index = 0; index < OPS_COMMAND_FRAME_LENGTH; index++)
	{
		local_frame[index] = pending_frame[index];
	}
	pending_frame_valid = 0U;
	__enable_irq();

	if (ops_command_unpack_frame(local_frame, &command) == 0U)
	{
		return;
	}

	ops_command_execute(&command);
}

