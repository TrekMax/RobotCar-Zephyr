#include <zephyr/ztest.h>

#include "robotcar/imu.h"

#define ROBOTCAR_ATT_HALF_PI_Z10000 15708
#define ROBOTCAR_ATT_ONE_DEG_Z10000 175

static void zassert_i16_near(int16_t actual, int16_t expected, int16_t tolerance)
{
	zassert_true((actual >= (expected - tolerance)) &&
			     (actual <= (expected + tolerance)),
		     "actual %d expected %d tolerance %d", actual, expected,
		     tolerance);
}

ZTEST(imu, test_decode_icm20948_accel_and_gyro_registers)
{
	const uint8_t registers[ROBOTCAR_IMU_ICM20948_SAMPLE_SIZE] = {
		0x03, 0xe8, 0xfc, 0x18, 0x40, 0x00,
		0x00, 0x0a, 0xff, 0xec, 0x00, 0x1e,
	};
	struct robotcar_report_imu_raw raw = { 0 };

	zassert_equal(robotcar_imu_decode_icm20948_sample(registers, &raw), 0);
	zassert_equal(raw.accel[0], 1000);
	zassert_equal(raw.accel[1], -1000);
	zassert_equal(raw.accel[2], 16384);
	zassert_equal(raw.gyro[0], 10);
	zassert_equal(raw.gyro[1], -20);
	zassert_equal(raw.gyro[2], 30);
	zassert_equal(raw.compass[0], 0);
	zassert_equal(raw.compass[1], 0);
	zassert_equal(raw.compass[2], 0);
}

ZTEST(imu, test_snapshot_is_marked_as_icm20948_when_raw_sample_is_available)
{
	const struct robotcar_report_imu_raw raw = {
		.gyro = { 1, 2, 3 },
		.accel = { 4, 5, 6 },
		.compass = { 0, 0, 0 },
	};
	struct robotcar_report_snapshot snapshot = { 0 };

	robotcar_imu_update_icm20948_snapshot(&snapshot, &raw);

	zassert_equal(snapshot.imu_type, ROBOTCAR_REPORT_IMU_ICM20948);
	zassert_equal(snapshot.imu_raw.gyro[2], 3);
	zassert_equal(snapshot.imu_raw.accel[1], 5);
	zassert_equal(snapshot.attitude.yaw_z10000, 0);
}

ZTEST(imu, test_attitude_estimator_reports_level_from_accel)
{
	struct robotcar_imu_attitude_estimator estimator;
	const struct robotcar_report_imu_raw raw = {
		.accel = { 0, 0, 16384 },
		.gyro = { 0, 0, 0 },
	};
	struct robotcar_report_attitude attitude = { 0 };

	robotcar_imu_attitude_init(&estimator);

	zassert_equal(robotcar_imu_update_icm20948_attitude(&estimator, &raw, 10u,
							   &attitude),
		      0);
	zassert_i16_near(attitude.roll_z10000, 0, 1);
	zassert_i16_near(attitude.pitch_z10000, 0, 1);
	zassert_i16_near(attitude.yaw_z10000, 0, 1);
}

ZTEST(imu, test_attitude_estimator_reports_roll_and_pitch_from_accel)
{
	struct robotcar_imu_attitude_estimator estimator;
	struct robotcar_report_attitude attitude = { 0 };

	robotcar_imu_attitude_init(&estimator);
	zassert_equal(robotcar_imu_update_icm20948_attitude(
			      &estimator,
			      &(const struct robotcar_report_imu_raw){
				      .accel = { 0, 16384, 0 },
			      },
			      10u, &attitude),
		      0);
	zassert_i16_near(attitude.roll_z10000, ROBOTCAR_ATT_HALF_PI_Z10000, 4);

	robotcar_imu_attitude_init(&estimator);
	zassert_equal(robotcar_imu_update_icm20948_attitude(
			      &estimator,
			      &(const struct robotcar_report_imu_raw){
				      .accel = { -16384, 0, 0 },
			      },
			      10u, &attitude),
		      0);
	zassert_i16_near(attitude.pitch_z10000, ROBOTCAR_ATT_HALF_PI_Z10000, 4);
}

ZTEST(imu, test_attitude_estimator_integrates_yaw_gyro)
{
	struct robotcar_imu_attitude_estimator estimator;
	const struct robotcar_report_imu_raw raw = {
		.accel = { 0, 0, 16384 },
		.gyro = { 0, 0, 131 },
	};
	struct robotcar_report_attitude attitude = { 0 };

	robotcar_imu_attitude_init(&estimator);

	zassert_equal(robotcar_imu_update_icm20948_attitude(&estimator, &raw, 1000u,
							   &attitude),
		      0);
	zassert_i16_near(attitude.yaw_z10000, ROBOTCAR_ATT_ONE_DEG_Z10000, 2);
}

ZTEST(imu, test_snapshot_can_be_cleared_to_no_imu)
{
	struct robotcar_report_snapshot snapshot = {
		.imu_type = ROBOTCAR_REPORT_IMU_ICM20948,
		.imu_raw = { .gyro = { 1, 2, 3 } },
	};

	robotcar_imu_clear_snapshot(&snapshot);

	zassert_equal(snapshot.imu_type, ROBOTCAR_REPORT_IMU_NONE);
	zassert_equal(snapshot.imu_raw.gyro[0], 0);
}

ZTEST(imu, test_null_arguments_are_rejected)
{
	struct robotcar_report_imu_raw raw;
	const uint8_t sample[ROBOTCAR_IMU_ICM20948_SAMPLE_SIZE] = { 0 };

	zassert_equal(robotcar_imu_decode_icm20948_sample(NULL, &raw), -1);
	zassert_equal(robotcar_imu_decode_icm20948_sample(sample, NULL), -1);
	zassert_equal(robotcar_imu_update_icm20948_attitude(NULL, &raw, 10u,
							   &(struct robotcar_report_attitude){ 0 }),
		      -1);
	zassert_equal(robotcar_imu_update_icm20948_attitude(
			      &(struct robotcar_imu_attitude_estimator){ 0 }, NULL,
			      10u, &(struct robotcar_report_attitude){ 0 }),
		      -1);
	zassert_equal(robotcar_imu_update_icm20948_attitude(
			      &(struct robotcar_imu_attitude_estimator){ 0 }, &raw, 0u,
			      &(struct robotcar_report_attitude){ 0 }),
		      -1);
	zassert_equal(robotcar_imu_update_icm20948_attitude(
			      &(struct robotcar_imu_attitude_estimator){ 0 }, &raw,
			      10u, NULL),
		      -1);
	robotcar_imu_update_icm20948_snapshot(NULL, &raw);
	robotcar_imu_update_icm20948_snapshot(&(struct robotcar_report_snapshot){ 0 },
					      NULL);
	robotcar_imu_clear_snapshot(NULL);
}

ZTEST_SUITE(imu, NULL, NULL, NULL, NULL, NULL);
