#include <zephyr/ztest.h>

#include "robotcar/bus_servo.h"

ZTEST(bus_servo, test_pack_move_packet_uses_big_endian_position_and_time)
{
	uint8_t out[ROBOTCAR_BUS_SERVO_MOVE_PACKET_SIZE];
	const uint8_t expected[] = {
		0xff, 0xff, 0x01, 0x07, 0x03, 0x2a,
		0x07, 0xd0, 0x00, 0x64, 0x8f,
	};

	zassert_equal(robotcar_bus_servo_pack_move(1, 2000, 100, 0, out,
						   sizeof(out)),
		      sizeof(expected));
	zassert_mem_equal(out, expected, sizeof(expected));
}

ZTEST(bus_servo, test_pack_move_applies_offset_and_clamps)
{
	uint8_t out[ROBOTCAR_BUS_SERVO_MOVE_PACKET_SIZE];

	zassert_equal(robotcar_bus_servo_pack_move(1, 50, 1, 0, out, sizeof(out)),
		      ROBOTCAR_BUS_SERVO_MOVE_PACKET_SIZE);
	zassert_equal(out[6], 0x00);
	zassert_equal(out[7], 0x60);
}

ZTEST(bus_servo, test_pack_torque_broadcast)
{
	uint8_t out[ROBOTCAR_BUS_SERVO_SIMPLE_PACKET_SIZE];
	const uint8_t expected[] = {0xff, 0xff, 0xfe, 0x04,
				    0x03, 0x28, 0x01, 0xd1};

	zassert_equal(robotcar_bus_servo_pack_torque(true, out, sizeof(out)),
		      sizeof(expected));
	zassert_mem_equal(out, expected, sizeof(expected));
}

ZTEST(bus_servo, test_pack_set_id_validates_range)
{
	uint8_t out[ROBOTCAR_BUS_SERVO_SIMPLE_PACKET_SIZE];

	zassert_equal(robotcar_bus_servo_pack_set_id(0, out, sizeof(out)), -1);
	zassert_equal(robotcar_bus_servo_pack_set_id(251, out, sizeof(out)), -1);
	zassert_equal(robotcar_bus_servo_pack_set_id(7, out, sizeof(out)),
		      ROBOTCAR_BUS_SERVO_SIMPLE_PACKET_SIZE);
}

ZTEST(bus_servo, test_pack_read_angle)
{
	uint8_t out[ROBOTCAR_BUS_SERVO_SIMPLE_PACKET_SIZE];
	const uint8_t expected[] = {0xff, 0xff, 0x03, 0x04,
				    0x02, 0x38, 0x02, 0xbc};

	zassert_equal(robotcar_bus_servo_pack_read_angle(3, out, sizeof(out)),
		      sizeof(expected));
	zassert_mem_equal(out, expected, sizeof(expected));
}

ZTEST(bus_servo, test_sync_move_packet_size_and_checksum)
{
	uint8_t out[ROBOTCAR_BUS_SERVO_SYNC_PACKET_SIZE];
	const uint16_t values[ROBOTCAR_BUS_SERVO_MAX_COUNT] = {
		2000, 2001, 2002, 2003, 2004, 2005
	};
	const int16_t offsets[ROBOTCAR_BUS_SERVO_MAX_COUNT] = {0};

	zassert_equal(robotcar_bus_servo_pack_sync_move(values, offsets, 100, out,
							sizeof(out)),
		      ROBOTCAR_BUS_SERVO_SYNC_PACKET_SIZE);
	zassert_equal(out[0], 0xff);
	zassert_equal(out[1], 0xff);
	zassert_equal(out[2], ROBOTCAR_BUS_SERVO_BROADCAST_ID);
	zassert_equal(out[3], 0x22);
	zassert_equal(out[37], robotcar_bus_servo_checksum(&out[2], 35));
}

ZTEST(bus_servo, test_parse_read_response)
{
	uint8_t id = 0;
	uint16_t value = 0;
	const uint8_t raw[ROBOTCAR_BUS_SERVO_RESPONSE_SIZE] = {
		0xff, 0xf5, 0x03, 0x04, 0x00, 0x07, 0xd0, 0x21,
	};

	zassert_true(robotcar_bus_servo_parse_read_response(raw, &id, &value));
	zassert_equal(id, 3);
	zassert_equal(value, 2000);
}

ZTEST(bus_servo, test_median_offset_uses_joint_specific_centers)
{
	const uint16_t medians[ROBOTCAR_BUS_SERVO_MAX_COUNT] = {
		2100, 2000, 2000, 2000, 1600, 3000
	};

	zassert_equal(robotcar_bus_servo_median_offset(1, medians), 100);
	zassert_equal(robotcar_bus_servo_median_offset(5, medians), 114);
	zassert_equal(robotcar_bus_servo_median_offset(6, medians), -100);
	zassert_equal(robotcar_bus_servo_median_offset(0, medians), 0);
}

ZTEST_SUITE(bus_servo, NULL, NULL, NULL, NULL, NULL);
