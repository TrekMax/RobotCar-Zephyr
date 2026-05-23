#include "robotcar/imu.h"

#include <math.h>
#include <stddef.h>

#define ROBOTCAR_IMU_PI 3.1415926536f
#define ROBOTCAR_IMU_TWO_PI 6.2831853072f
#define ROBOTCAR_IMU_DEG_TO_RAD 0.0174532925f
#define ROBOTCAR_IMU_ICM20948_GYRO_LSB_PER_DPS 131.0f
#define ROBOTCAR_IMU_ATTITUDE_SCALE 10000.0f
#define ROBOTCAR_IMU_COMPLEMENTARY_ALPHA 0.98f

static int16_t read_be_i16(const uint8_t *data)
{
	return (int16_t)(((uint16_t)data[0] << 8) | data[1]);
}

static float wrap_pi(float value)
{
	while (value > ROBOTCAR_IMU_PI) {
		value -= ROBOTCAR_IMU_TWO_PI;
	}
	while (value < -ROBOTCAR_IMU_PI) {
		value += ROBOTCAR_IMU_TWO_PI;
	}
	return value;
}

static int16_t rad_to_z10000(float rad)
{
	float scaled = wrap_pi(rad) * ROBOTCAR_IMU_ATTITUDE_SCALE;

	if (scaled > 32767.0f) {
		return 32767;
	}
	if (scaled < -32768.0f) {
		return -32768;
	}
	if (scaled >= 0.0f) {
		scaled += 0.5f;
	} else {
		scaled -= 0.5f;
	}
	return (int16_t)scaled;
}

int robotcar_imu_decode_icm20948_sample(const uint8_t sample[12],
					struct robotcar_report_imu_raw *raw)
{
	if ((sample == NULL) || (raw == NULL)) {
		return -1;
	}

	raw->accel[0] = read_be_i16(&sample[0]);
	raw->accel[1] = read_be_i16(&sample[2]);
	raw->accel[2] = read_be_i16(&sample[4]);
	raw->gyro[0] = read_be_i16(&sample[6]);
	raw->gyro[1] = read_be_i16(&sample[8]);
	raw->gyro[2] = read_be_i16(&sample[10]);
	for (size_t i = 0; i < 3u; i++) {
		raw->compass[i] = 0;
	}

	return 0;
}

void robotcar_imu_attitude_init(struct robotcar_imu_attitude_estimator *estimator)
{
	if (estimator == NULL) {
		return;
	}

	*estimator = (struct robotcar_imu_attitude_estimator){ 0 };
}

int robotcar_imu_update_icm20948_attitude(
	struct robotcar_imu_attitude_estimator *estimator,
	const struct robotcar_report_imu_raw *raw, uint16_t dt_ms,
	struct robotcar_report_attitude *attitude)
{
	const float ax = raw != NULL ? (float)raw->accel[0] : 0.0f;
	const float ay = raw != NULL ? (float)raw->accel[1] : 0.0f;
	const float az = raw != NULL ? (float)raw->accel[2] : 0.0f;
	const float dt_s = (float)dt_ms / 1000.0f;
	float accel_roll;
	float accel_pitch;
	float gyro_roll;
	float gyro_pitch;

	if ((estimator == NULL) || (raw == NULL) || (dt_ms == 0u) ||
	    (attitude == NULL)) {
		return -1;
	}

	accel_roll = atan2f(ay, az);
	accel_pitch = atan2f(-ax, sqrtf((ay * ay) + (az * az)));
	if (!estimator->initialized) {
		estimator->roll_rad = accel_roll;
		estimator->pitch_rad = accel_pitch;
		estimator->yaw_rad = 0.0f;
		estimator->initialized = true;
	}

	gyro_roll = estimator->roll_rad +
		    ((float)raw->gyro[0] / ROBOTCAR_IMU_ICM20948_GYRO_LSB_PER_DPS) *
			    ROBOTCAR_IMU_DEG_TO_RAD * dt_s;
	gyro_pitch = estimator->pitch_rad +
		     ((float)raw->gyro[1] / ROBOTCAR_IMU_ICM20948_GYRO_LSB_PER_DPS) *
			     ROBOTCAR_IMU_DEG_TO_RAD * dt_s;
	estimator->roll_rad =
		wrap_pi((ROBOTCAR_IMU_COMPLEMENTARY_ALPHA * gyro_roll) +
			((1.0f - ROBOTCAR_IMU_COMPLEMENTARY_ALPHA) * accel_roll));
	estimator->pitch_rad =
		wrap_pi((ROBOTCAR_IMU_COMPLEMENTARY_ALPHA * gyro_pitch) +
			((1.0f - ROBOTCAR_IMU_COMPLEMENTARY_ALPHA) * accel_pitch));
	estimator->yaw_rad = wrap_pi(
		estimator->yaw_rad +
		((float)raw->gyro[2] / ROBOTCAR_IMU_ICM20948_GYRO_LSB_PER_DPS) *
			ROBOTCAR_IMU_DEG_TO_RAD * dt_s);

	attitude->roll_z10000 = rad_to_z10000(estimator->roll_rad);
	attitude->pitch_z10000 = rad_to_z10000(estimator->pitch_rad);
	attitude->yaw_z10000 = rad_to_z10000(estimator->yaw_rad);
	return 0;
}

void robotcar_imu_update_icm20948_snapshot(
	struct robotcar_report_snapshot *snapshot,
	const struct robotcar_report_imu_raw *raw)
{
	if ((snapshot == NULL) || (raw == NULL)) {
		return;
	}

	snapshot->imu_type = ROBOTCAR_REPORT_IMU_ICM20948;
	snapshot->imu_raw = *raw;
	snapshot->attitude = (struct robotcar_report_attitude){ 0 };
}

void robotcar_imu_clear_snapshot(struct robotcar_report_snapshot *snapshot)
{
	if (snapshot == NULL) {
		return;
	}

	snapshot->imu_type = ROBOTCAR_REPORT_IMU_NONE;
	snapshot->imu_raw = (struct robotcar_report_imu_raw){ 0 };
	snapshot->attitude = (struct robotcar_report_attitude){ 0 };
}
