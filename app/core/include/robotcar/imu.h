#ifndef ROBOTCAR_IMU_H
#define ROBOTCAR_IMU_H

#include <stdint.h>

#include "robotcar/report_service.h"

#define ROBOTCAR_IMU_ICM20948_SAMPLE_SIZE 12u

int robotcar_imu_decode_icm20948_sample(const uint8_t sample[12],
					struct robotcar_report_imu_raw *raw);
void robotcar_imu_update_icm20948_snapshot(
	struct robotcar_report_snapshot *snapshot,
	const struct robotcar_report_imu_raw *raw);
void robotcar_imu_clear_snapshot(struct robotcar_report_snapshot *snapshot);

#endif
