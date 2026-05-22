#ifndef ROBOTCAR_BUS_SERVO_H
#define ROBOTCAR_BUS_SERVO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ROBOTCAR_BUS_SERVO_MAX_COUNT 6u
#define ROBOTCAR_BUS_SERVO_HEAD 0xffu
#define ROBOTCAR_BUS_SERVO_READ_HEAD2 0xf5u
#define ROBOTCAR_BUS_SERVO_BROADCAST_ID 0xfeu
#define ROBOTCAR_BUS_SERVO_MEDIAN_VALUE 2000u
#define ROBOTCAR_BUS_SERVO_MID_VAL_ID5 1486u
#define ROBOTCAR_BUS_SERVO_MID_VAL_ID6 3100u
#define ROBOTCAR_BUS_SERVO_MIN_VALUE 96u
#define ROBOTCAR_BUS_SERVO_MAX_VALUE 4000u
#define ROBOTCAR_BUS_SERVO_MOVE_PACKET_SIZE 11u
#define ROBOTCAR_BUS_SERVO_SIMPLE_PACKET_SIZE 8u
#define ROBOTCAR_BUS_SERVO_SYNC_PACKET_SIZE 38u
#define ROBOTCAR_BUS_SERVO_RESPONSE_SIZE 8u

int16_t robotcar_bus_servo_median_offset(
	uint8_t id, const uint16_t median_values[ROBOTCAR_BUS_SERVO_MAX_COUNT]);
uint8_t robotcar_bus_servo_checksum(const uint8_t *data, size_t len);
int robotcar_bus_servo_pack_move(uint8_t id, uint16_t value, uint16_t time_ms,
				 int16_t median_offset, uint8_t *out,
				 size_t out_size);
int robotcar_bus_servo_pack_torque(bool enable, uint8_t *out, size_t out_size);
int robotcar_bus_servo_pack_set_id(uint8_t id, uint8_t *out, size_t out_size);
int robotcar_bus_servo_pack_read_angle(uint8_t id, uint8_t *out,
				       size_t out_size);
int robotcar_bus_servo_pack_sync_move(
	const uint16_t values[ROBOTCAR_BUS_SERVO_MAX_COUNT],
	const int16_t offsets[ROBOTCAR_BUS_SERVO_MAX_COUNT], uint16_t time_ms,
	uint8_t *out, size_t out_size);
bool robotcar_bus_servo_parse_read_response(
	const uint8_t raw[ROBOTCAR_BUS_SERVO_RESPONSE_SIZE], uint8_t *id,
	uint16_t *value);

#endif
