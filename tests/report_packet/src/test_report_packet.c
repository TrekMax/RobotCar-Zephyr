#include <zephyr/ztest.h>

#include "robotcar/protocol.h"
#include "robotcar/report_packet.h"

static void assert_checksum_valid(const uint8_t *packet, int len)
{
	zassert_equal(packet[len - 1],
		      robotcar_protocol_checksum(&packet[2], (size_t)packet[2] - 1u));
}

ZTEST(report_packet, test_version_packet_matches_legacy_reply_id)
{
	uint8_t packet[8];
	const int len = robotcar_report_pack_version(1, 2, packet, sizeof(packet));

	zassert_equal(len, 7);
	zassert_equal(packet[0], ROBOTCAR_PTO_HEAD);
	zassert_equal(packet[1], ROBOTCAR_PTO_REPLY_ID);
	zassert_equal(packet[2], 5);
	zassert_equal(packet[3], ROBOTCAR_FUNC_VERSION);
	zassert_equal(packet[4], 1);
	zassert_equal(packet[5], 2);
	assert_checksum_valid(packet, len);
}

ZTEST(report_packet, test_speed_packet_uses_little_endian_signed_values)
{
	uint8_t packet[12];
	const struct robotcar_report_speed speed = {
		.vx = 0x1234,
		.vy = -2,
		.vz = 300,
		.voltage_z10 = 120,
	};
	const int len = robotcar_report_pack_speed(&speed, packet, sizeof(packet));

	zassert_equal(len, 12);
	zassert_equal(packet[1], ROBOTCAR_PTO_REPLY_ID);
	zassert_equal(packet[2], 10);
	zassert_equal(packet[3], ROBOTCAR_FUNC_REPORT_SPEED);
	zassert_equal(packet[4], 0x34);
	zassert_equal(packet[5], 0x12);
	zassert_equal(packet[6], 0xfe);
	zassert_equal(packet[7], 0xff);
	zassert_equal(packet[8], 0x2c);
	zassert_equal(packet[9], 0x01);
	zassert_equal(packet[10], 120);
	assert_checksum_valid(packet, len);
}

ZTEST(report_packet, test_encoder_packet_packs_four_signed_32_bit_counts)
{
	uint8_t packet[21];
	const int32_t counts[4] = { 1, -2, 0x12345678, -0x01020304 };
	const int len = robotcar_report_pack_encoder(counts, packet, sizeof(packet));

	zassert_equal(len, 21);
	zassert_equal(packet[2], 19);
	zassert_equal(packet[3], ROBOTCAR_FUNC_REPORT_ENCODER);
	zassert_equal(packet[4], 0x01);
	zassert_equal(packet[5], 0x00);
	zassert_equal(packet[8], 0xfe);
	zassert_equal(packet[9], 0xff);
	zassert_equal(packet[12], 0x78);
	zassert_equal(packet[13], 0x56);
	zassert_equal(packet[14], 0x34);
	zassert_equal(packet[15], 0x12);
	zassert_equal(packet[16], 0xfc);
	zassert_equal(packet[17], 0xfc);
	zassert_equal(packet[18], 0xfd);
	zassert_equal(packet[19], 0xfe);
	assert_checksum_valid(packet, len);
}

ZTEST(report_packet, test_imu_raw_packet_packs_nine_i16_values)
{
	uint8_t packet[23];
	const struct robotcar_report_imu_raw raw = {
		.gyro = { 1, -2, 3 },
		.accel = { -4, 5, -6 },
		.compass = { 7, -8, 9 },
	};
	const int len = robotcar_report_pack_imu_raw(ROBOTCAR_FUNC_REPORT_ICM_RAW,
						    &raw, packet, sizeof(packet));

	zassert_equal(len, 23);
	zassert_equal(packet[2], 21);
	zassert_equal(packet[3], ROBOTCAR_FUNC_REPORT_ICM_RAW);
	zassert_equal(packet[4], 0x01);
	zassert_equal(packet[5], 0x00);
	zassert_equal(packet[6], 0xfe);
	zassert_equal(packet[7], 0xff);
	zassert_equal(packet[20], 0x09);
	zassert_equal(packet[21], 0x00);
	assert_checksum_valid(packet, len);
}

ZTEST(report_packet, test_attitude_packet_packs_scaled_radian_values)
{
	uint8_t packet[11];
	const struct robotcar_report_attitude attitude = {
		.roll_z10000 = 100,
		.pitch_z10000 = -200,
		.yaw_z10000 = 300,
	};
	const int len =
		robotcar_report_pack_attitude(&attitude, packet, sizeof(packet));

	zassert_equal(len, 11);
	zassert_equal(packet[2], 9);
	zassert_equal(packet[3], ROBOTCAR_FUNC_REPORT_IMU_ATT);
	zassert_equal(packet[4], 0x64);
	zassert_equal(packet[5], 0x00);
	zassert_equal(packet[6], 0x38);
	zassert_equal(packet[7], 0xff);
	zassert_equal(packet[8], 0x2c);
	zassert_equal(packet[9], 0x01);
	assert_checksum_valid(packet, len);
}

ZTEST(report_packet, test_car_type_packet_packs_runtime_setting)
{
	uint8_t packet[8];
	const int len = robotcar_report_pack_car_type(ROBOTCAR_CAR_SUNRISE, packet,
						     sizeof(packet));

	zassert_equal(len, 7);
	zassert_equal(packet[1], ROBOTCAR_PTO_REPLY_ID);
	zassert_equal(packet[2], 5);
	zassert_equal(packet[3], ROBOTCAR_FUNC_CAR_TYPE);
	zassert_equal(packet[4], ROBOTCAR_CAR_SUNRISE);
	zassert_equal(packet[5], 0);
	assert_checksum_valid(packet, len);
}

ZTEST(report_packet, test_pid_packet_packs_scaled_gain_values)
{
	uint8_t packet[12];
	const struct robotcar_pid_gains gains = {
		.kp = 1.25f,
		.ki = 0.06f,
		.kd = 0.5f,
	};
	const int len = robotcar_report_pack_pid(ROBOTCAR_FUNC_SET_MOTOR_PID, &gains,
						packet, sizeof(packet));

	zassert_equal(len, 11);
	zassert_equal(packet[2], 9);
	zassert_equal(packet[3], ROBOTCAR_FUNC_SET_MOTOR_PID);
	zassert_equal(packet[4], 0xe2);
	zassert_equal(packet[5], 0x04);
	zassert_equal(packet[6], 0x3c);
	zassert_equal(packet[7], 0x00);
	zassert_equal(packet[8], 0xf4);
	zassert_equal(packet[9], 0x01);
	assert_checksum_valid(packet, len);
}

ZTEST(report_packet, test_motor_pwm_packet_packs_four_signed_values)
{
	const int16_t pwm[4] = { 1620, -1620, 3600, -3600 };
	uint8_t packet[16];

	const int len = robotcar_report_pack_motor_pwm(pwm, packet, sizeof(packet));

	zassert_equal(len, 13);
	zassert_equal(packet[0], ROBOTCAR_PTO_HEAD);
	zassert_equal(packet[1], ROBOTCAR_PTO_REPLY_ID);
	zassert_equal(packet[2], 0x0b);
	zassert_equal(packet[3], ROBOTCAR_FUNC_MOTOR);
	zassert_equal(packet[4], 0x54);
	zassert_equal(packet[5], 0x06);
	zassert_equal(packet[6], 0xac);
	zassert_equal(packet[7], 0xf9);
	zassert_equal(packet[8], 0x10);
	zassert_equal(packet[9], 0x0e);
	zassert_equal(packet[10], 0xf0);
	zassert_equal(packet[11], 0xf1);
	assert_checksum_valid(packet, len);
}

ZTEST(report_packet, test_invalid_arguments_are_rejected)
{
	uint8_t packet[23];
	const struct robotcar_report_speed speed = { 0 };
	const struct robotcar_report_imu_raw raw = { 0 };

	zassert_equal(robotcar_report_pack_version(1, 2, NULL, sizeof(packet)), -1);
	zassert_equal(robotcar_report_pack_speed(NULL, packet, sizeof(packet)), -1);
	zassert_equal(robotcar_report_pack_speed(&speed, packet, 11), -1);
	zassert_equal(robotcar_report_pack_encoder(NULL, packet, sizeof(packet)), -1);
	zassert_equal(robotcar_report_pack_imu_raw(ROBOTCAR_FUNC_BEEP, &raw, packet,
						  sizeof(packet)),
		      -1);
	zassert_equal(robotcar_report_pack_attitude(NULL, packet, sizeof(packet)), -1);
	zassert_equal(robotcar_report_pack_pid(ROBOTCAR_FUNC_BEEP, NULL, packet,
					      sizeof(packet)),
		      -1);
	zassert_equal(robotcar_report_pack_motor_pwm(NULL, packet, sizeof(packet)), -1);
}

ZTEST_SUITE(report_packet, NULL, NULL, NULL, NULL, NULL);
