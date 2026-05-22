#include "robotcar/sbus.h"

#include <stddef.h>
#include <string.h>

static int16_t apply_deadband(int16_t value)
{
	if ((value > -ROBOTCAR_SBUS_DEADBAND) && (value < ROBOTCAR_SBUS_DEADBAND)) {
		return 0;
	}
	return value;
}

static void center_primary_channels(struct robotcar_sbus_frame *frame)
{
	for (size_t i = 0; i < 4; i++) {
		frame->channels[i] = ROBOTCAR_SBUS_MIDDLE_VALUE;
	}
}

void robotcar_sbus_parser_init(struct robotcar_sbus_parser *parser)
{
	if (parser == NULL) {
		return;
	}

	*parser = (struct robotcar_sbus_parser){ 0 };
}

enum robotcar_sbus_result robotcar_sbus_parse_byte(
	struct robotcar_sbus_parser *parser, uint8_t byte,
	struct robotcar_sbus_frame *frame)
{
	if (parser == NULL) {
		return ROBOTCAR_SBUS_FRAME_DROPPED;
	}

	if (!parser->started) {
		if (byte == ROBOTCAR_SBUS_START) {
			parser->started = true;
			parser->index = 0;
			parser->buffer[0] = byte;
		}
		return ROBOTCAR_SBUS_WAITING;
	}

	parser->index++;
	if (parser->index >= ROBOTCAR_SBUS_FRAME_SIZE) {
		parser->started = false;
		parser->index = 0;
		return ROBOTCAR_SBUS_FRAME_DROPPED;
	}
	parser->buffer[parser->index] = byte;

	if (parser->index < (ROBOTCAR_SBUS_FRAME_SIZE - 1u)) {
		return ROBOTCAR_SBUS_WAITING;
	}

	parser->started = false;
	parser->index = 0;
	if (robotcar_sbus_parse_frame(parser->buffer, frame)) {
		return ROBOTCAR_SBUS_FRAME_READY;
	}
	return ROBOTCAR_SBUS_FRAME_DROPPED;
}

bool robotcar_sbus_parse_frame(const uint8_t raw[ROBOTCAR_SBUS_FRAME_SIZE],
			       struct robotcar_sbus_frame *frame)
{
	if ((raw == NULL) || (frame == NULL) || (raw[0] != ROBOTCAR_SBUS_START) ||
	    (raw[ROBOTCAR_SBUS_FRAME_SIZE - 1u] != ROBOTCAR_SBUS_END)) {
		return false;
	}

	memset(frame, 0, sizeof(*frame));
	frame->channels[0] = (int16_t)((raw[1] | raw[2] << 8) & 0x07ff);
	frame->channels[1] = (int16_t)((raw[2] >> 3 | raw[3] << 5) & 0x07ff);
	frame->channels[2] =
		(int16_t)((raw[3] >> 6 | raw[4] << 2 | raw[5] << 10) & 0x07ff);
	frame->channels[3] = (int16_t)((raw[5] >> 1 | raw[6] << 7) & 0x07ff);
	frame->channels[4] = (int16_t)((raw[6] >> 4 | raw[7] << 4) & 0x07ff);
	frame->channels[5] =
		(int16_t)((raw[7] >> 7 | raw[8] << 1 | raw[9] << 9) & 0x07ff);
	frame->channels[6] = (int16_t)((raw[9] >> 2 | raw[10] << 6) & 0x07ff);
	frame->channels[7] = (int16_t)((raw[10] >> 5 | raw[11] << 3) & 0x07ff);
	frame->channels[8] = (int16_t)((raw[12] | raw[13] << 8) & 0x07ff);
	frame->channels[9] = (int16_t)((raw[13] >> 3 | raw[14] << 5) & 0x07ff);
	frame->channels[10] =
		(int16_t)((raw[14] >> 6 | raw[15] << 2 | raw[16] << 10) & 0x07ff);
	frame->channels[11] = (int16_t)((raw[16] >> 1 | raw[17] << 7) & 0x07ff);
	frame->channels[12] = (int16_t)((raw[17] >> 4 | raw[18] << 4) & 0x07ff);
	frame->channels[13] =
		(int16_t)((raw[18] >> 7 | raw[19] << 1 | raw[20] << 9) & 0x07ff);
	frame->channels[14] = (int16_t)((raw[20] >> 2 | raw[21] << 6) & 0x07ff);
	frame->channels[15] = (int16_t)((raw[21] >> 5 | raw[22] << 3) & 0x07ff);

	frame->digital_ch17 = (raw[23] & (1u << 0)) != 0u;
	frame->digital_ch18 = (raw[23] & (1u << 1)) != 0u;
	frame->channels[16] = frame->digital_ch17 ? 2047 : 0;
	frame->channels[17] = frame->digital_ch18 ? 2047 : 0;

	frame->signal = ROBOTCAR_SBUS_SIGNAL_OK;
	if ((raw[23] & (1u << 2)) != 0u) {
		frame->signal = ROBOTCAR_SBUS_SIGNAL_LOST;
		center_primary_channels(frame);
	} else if ((raw[23] & (1u << 3)) != 0u) {
		frame->signal = ROBOTCAR_SBUS_SIGNAL_FAILSAFE;
		center_primary_channels(frame);
	}

	return true;
}

int robotcar_sbus_to_motion(enum robotcar_car_type car_type,
			    const struct robotcar_sbus_frame *frame,
			    struct robotcar_motion_command *command)
{
	if ((frame == NULL) || (command == NULL)) {
		return -1;
	}

	const int16_t value_x =
		apply_deadband((int16_t)(-(frame->channels[2] -
					   ROBOTCAR_SBUS_MIDDLE_VALUE)));
	const int16_t value_y = apply_deadband(
		(int16_t)(frame->channels[3] - ROBOTCAR_SBUS_MIDDLE_VALUE));
	const int16_t value_z = apply_deadband(
		(int16_t)(frame->channels[0] - ROBOTCAR_SBUS_MIDDLE_VALUE));

	*command = (struct robotcar_motion_command){ 0 };
	switch (car_type) {
	case ROBOTCAR_CAR_MECANUM:
	case ROBOTCAR_CAR_MECANUM_MAX:
	case ROBOTCAR_CAR_MECANUM_MINI:
	case ROBOTCAR_CAR_SUNRISE:
		command->vx = (int16_t)((float)value_x * 1.2f);
		command->vy = (int16_t)((float)value_y * 1.2f);
		command->vz = (int16_t)(value_z * 5);
		return 0;
	case ROBOTCAR_CAR_FOURWHEEL:
		command->vx = (int16_t)((float)value_x * 1.2f);
		command->vy = 0;
		command->vz = (int16_t)(value_z * 6);
		return 0;
	case ROBOTCAR_CAR_ACKERMAN:
		command->vx = (int16_t)((float)value_x * 2.3f);
		command->vy = value_z / 18;
		command->vz = 0;
		return 0;
	case ROBOTCAR_CAR_TYPE_NONE:
	default:
		return -1;
	}
}
