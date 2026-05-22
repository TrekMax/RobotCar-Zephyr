#include "robotcar/bus_servo.h"

int16_t robotcar_bus_servo_median_offset(
	uint8_t id, const uint16_t median_values[ROBOTCAR_BUS_SERVO_MAX_COUNT])
{
	(void)id;
	(void)median_values;
	return 0;
}

uint8_t robotcar_bus_servo_checksum(const uint8_t *data, size_t len)
{
	(void)data;
	(void)len;
	return 0;
}

int robotcar_bus_servo_pack_move(uint8_t id, uint16_t value, uint16_t time_ms,
				 int16_t median_offset, uint8_t *out,
				 size_t out_size)
{
	(void)id;
	(void)value;
	(void)time_ms;
	(void)median_offset;
	(void)out;
	(void)out_size;
	return -1;
}

int robotcar_bus_servo_pack_torque(bool enable, uint8_t *out, size_t out_size)
{
	(void)enable;
	(void)out;
	(void)out_size;
	return -1;
}

int robotcar_bus_servo_pack_set_id(uint8_t id, uint8_t *out, size_t out_size)
{
	(void)id;
	(void)out;
	(void)out_size;
	return -1;
}

int robotcar_bus_servo_pack_read_angle(uint8_t id, uint8_t *out,
				       size_t out_size)
{
	(void)id;
	(void)out;
	(void)out_size;
	return -1;
}

int robotcar_bus_servo_pack_sync_move(
	const uint16_t values[ROBOTCAR_BUS_SERVO_MAX_COUNT],
	const int16_t offsets[ROBOTCAR_BUS_SERVO_MAX_COUNT], uint16_t time_ms,
	uint8_t *out, size_t out_size)
{
	(void)values;
	(void)offsets;
	(void)time_ms;
	(void)out;
	(void)out_size;
	return -1;
}

bool robotcar_bus_servo_parse_read_response(
	const uint8_t raw[ROBOTCAR_BUS_SERVO_RESPONSE_SIZE], uint8_t *id,
	uint16_t *value)
{
	(void)raw;
	(void)id;
	(void)value;
	return false;
}
