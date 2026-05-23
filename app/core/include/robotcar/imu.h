#ifndef ROBOTCAR_IMU_H
#define ROBOTCAR_IMU_H

#include <stdbool.h>
#include <stdint.h>

#include "robotcar/report_service.h"

#define ROBOTCAR_IMU_ICM20948_SAMPLE_SIZE 12u

struct robotcar_imu_attitude_estimator {
	bool initialized;
	float roll_rad;
	float pitch_rad;
	float yaw_rad;
};

int robotcar_imu_decode_icm20948_sample(const uint8_t sample[12],
					struct robotcar_report_imu_raw *raw);
void robotcar_imu_attitude_init(struct robotcar_imu_attitude_estimator *estimator);
int robotcar_imu_update_icm20948_attitude(
	struct robotcar_imu_attitude_estimator *estimator,
	const struct robotcar_report_imu_raw *raw, uint16_t dt_ms,
	struct robotcar_report_attitude *attitude);
void robotcar_imu_update_icm20948_snapshot(
	struct robotcar_report_snapshot *snapshot,
	const struct robotcar_report_imu_raw *raw);
void robotcar_imu_clear_snapshot(struct robotcar_report_snapshot *snapshot);

#endif
