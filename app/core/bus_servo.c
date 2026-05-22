#include "robotcar/bus_servo.h"

static uint16_t clamp_position(int32_t value)
{
	if (value > ROBOTCAR_BUS_SERVO_MAX_VALUE) {
		return ROBOTCAR_BUS_SERVO_MAX_VALUE;
	}
	if (value < ROBOTCAR_BUS_SERVO_MIN_VALUE) {
		return ROBOTCAR_BUS_SERVO_MIN_VALUE;
	}
	return (uint16_t)value;
}

int16_t robotcar_bus_servo_median_offset(
	uint8_t id, const uint16_t median_values[ROBOTCAR_BUS_SERVO_MAX_COUNT])
{
	uint16_t base = ROBOTCAR_BUS_SERVO_MEDIAN_VALUE;

	if ((median_values == NULL) || (id < 1u) || (id > ROBOTCAR_BUS_SERVO_MAX_COUNT)) {
		return 0;
	}
	if (id == 5u) {
		base = ROBOTCAR_BUS_SERVO_MID_VAL_ID5;
	} else if (id == 6u) {
		base = ROBOTCAR_BUS_SERVO_MID_VAL_ID6;
	}

	return (int16_t)((int32_t)median_values[id - 1u] - (int32_t)base);
}

uint8_t robotcar_bus_servo_checksum(const uint8_t *data, size_t len)
{
	uint8_t sum = 0;

	if (data == NULL) {
		return 0;
	}
	for (size_t i = 0; i < len; i++) {
		sum = (uint8_t)(sum + data[i]);
	}
	return (uint8_t)(~sum);
}

int robotcar_bus_servo_pack_move(uint8_t id, uint16_t value, uint16_t time_ms,
				 int16_t median_offset, uint8_t *out,
				 size_t out_size)
{
	if ((out == NULL) || (out_size < ROBOTCAR_BUS_SERVO_MOVE_PACKET_SIZE)) {
		return -1;
	}

	const uint16_t position =
		clamp_position((int32_t)value + (int32_t)median_offset);

	out[0] = ROBOTCAR_BUS_SERVO_HEAD;
	out[1] = ROBOTCAR_BUS_SERVO_HEAD;
	out[2] = id;
	out[3] = 0x07;
	out[4] = 0x03;
	out[5] = 0x2a;
	out[6] = (uint8_t)(position >> 8);
	out[7] = (uint8_t)position;
	out[8] = (uint8_t)(time_ms >> 8);
	out[9] = (uint8_t)time_ms;
	out[10] = robotcar_bus_servo_checksum(&out[2], 8);

	return ROBOTCAR_BUS_SERVO_MOVE_PACKET_SIZE;
}

int robotcar_bus_servo_pack_torque(bool enable, uint8_t *out, size_t out_size)
{
	if ((out == NULL) || (out_size < ROBOTCAR_BUS_SERVO_SIMPLE_PACKET_SIZE)) {
		return -1;
	}

	out[0] = ROBOTCAR_BUS_SERVO_HEAD;
	out[1] = ROBOTCAR_BUS_SERVO_HEAD;
	out[2] = ROBOTCAR_BUS_SERVO_BROADCAST_ID;
	out[3] = 0x04;
	out[4] = 0x03;
	out[5] = 0x28;
	out[6] = enable ? 0x01 : 0x00;
	out[7] = robotcar_bus_servo_checksum(&out[2], 5);

	return ROBOTCAR_BUS_SERVO_SIMPLE_PACKET_SIZE;
}

int robotcar_bus_servo_pack_set_id(uint8_t id, uint8_t *out, size_t out_size)
{
	if ((out == NULL) || (out_size < ROBOTCAR_BUS_SERVO_SIMPLE_PACKET_SIZE) ||
	    (id < 1u) || (id > 250u)) {
		return -1;
	}

	out[0] = ROBOTCAR_BUS_SERVO_HEAD;
	out[1] = ROBOTCAR_BUS_SERVO_HEAD;
	out[2] = ROBOTCAR_BUS_SERVO_BROADCAST_ID;
	out[3] = 0x04;
	out[4] = 0x03;
	out[5] = 0x05;
	out[6] = id;
	out[7] = robotcar_bus_servo_checksum(&out[2], 5);

	return ROBOTCAR_BUS_SERVO_SIMPLE_PACKET_SIZE;
}

int robotcar_bus_servo_pack_read_angle(uint8_t id, uint8_t *out,
				       size_t out_size)
{
	if ((out == NULL) || (out_size < ROBOTCAR_BUS_SERVO_SIMPLE_PACKET_SIZE)) {
		return -1;
	}

	out[0] = ROBOTCAR_BUS_SERVO_HEAD;
	out[1] = ROBOTCAR_BUS_SERVO_HEAD;
	out[2] = id;
	out[3] = 0x04;
	out[4] = 0x02;
	out[5] = 0x38;
	out[6] = 0x02;
	out[7] = robotcar_bus_servo_checksum(&out[2], 5);

	return ROBOTCAR_BUS_SERVO_SIMPLE_PACKET_SIZE;
}

int robotcar_bus_servo_pack_sync_move(
	const uint16_t values[ROBOTCAR_BUS_SERVO_MAX_COUNT],
	const int16_t offsets[ROBOTCAR_BUS_SERVO_MAX_COUNT], uint16_t time_ms,
	uint8_t *out, size_t out_size)
{
	if ((values == NULL) || (offsets == NULL) || (out == NULL) ||
	    (out_size < ROBOTCAR_BUS_SERVO_SYNC_PACKET_SIZE)) {
		return -1;
	}

	out[0] = ROBOTCAR_BUS_SERVO_HEAD;
	out[1] = ROBOTCAR_BUS_SERVO_HEAD;
	out[2] = ROBOTCAR_BUS_SERVO_BROADCAST_ID;
	out[3] = 0x22;
	out[4] = 0x83;
	out[5] = 0x2a;
	out[6] = 0x04;

	size_t index = 7;
	for (uint8_t i = 0; i < ROBOTCAR_BUS_SERVO_MAX_COUNT; i++) {
		const uint16_t position =
			clamp_position((int32_t)values[i] + (int32_t)offsets[i]);

		out[index++] = (uint8_t)(i + 1u);
		out[index++] = (uint8_t)(position >> 8);
		out[index++] = (uint8_t)position;
		out[index++] = (uint8_t)(time_ms >> 8);
		out[index++] = (uint8_t)time_ms;
	}
	const size_t checksum_len = index - 2u;

	out[index++] = robotcar_bus_servo_checksum(&out[2], checksum_len);

	return (int)index;
}

bool robotcar_bus_servo_parse_read_response(
	const uint8_t raw[ROBOTCAR_BUS_SERVO_RESPONSE_SIZE], uint8_t *id,
	uint16_t *value)
{
	if ((raw == NULL) || (id == NULL) || (value == NULL) ||
	    (raw[0] != ROBOTCAR_BUS_SERVO_HEAD) ||
	    (raw[1] != ROBOTCAR_BUS_SERVO_READ_HEAD2) ||
	    (robotcar_bus_servo_checksum(&raw[2], 5) != raw[7])) {
		return false;
	}

	*id = raw[2];
	*value = ((uint16_t)raw[5] << 8) | raw[6];
	return true;
}
