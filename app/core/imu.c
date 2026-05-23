#include "robotcar/imu.h"

#include <stddef.h>

static int16_t read_be_i16(const uint8_t *data)
{
	return (int16_t)(((uint16_t)data[0] << 8) | data[1]);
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
