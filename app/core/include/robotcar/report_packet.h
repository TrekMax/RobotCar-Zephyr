#ifndef ROBOTCAR_REPORT_PACKET_H
#define ROBOTCAR_REPORT_PACKET_H

#include <stddef.h>
#include <stdint.h>

#include "robotcar/settings.h"

struct robotcar_report_speed {
	int16_t vx;
	int16_t vy;
	int16_t vz;
	uint8_t voltage_z10;
};

struct robotcar_report_imu_raw {
	int16_t gyro[3];
	int16_t accel[3];
	int16_t compass[3];
};

struct robotcar_report_attitude {
	int16_t roll_z10000;
	int16_t pitch_z10000;
	int16_t yaw_z10000;
};

int robotcar_report_pack_version(uint8_t major, uint8_t minor, uint8_t *out,
				 size_t out_size);
int robotcar_report_pack_speed(const struct robotcar_report_speed *speed,
			       uint8_t *out, size_t out_size);
int robotcar_report_pack_encoder(const int32_t counts[4], uint8_t *out,
				 size_t out_size);
int robotcar_report_pack_imu_raw(uint8_t function,
				 const struct robotcar_report_imu_raw *raw,
				 uint8_t *out, size_t out_size);
int robotcar_report_pack_attitude(const struct robotcar_report_attitude *attitude,
				  uint8_t *out, size_t out_size);
int robotcar_report_pack_car_type(enum robotcar_car_type car_type, uint8_t *out,
				  size_t out_size);
int robotcar_report_pack_ackerman_default(uint8_t angle, uint8_t *out,
					  size_t out_size);
int robotcar_report_pack_pid(uint8_t function,
			     const struct robotcar_pid_gains *gains, uint8_t *out,
			     size_t out_size);
int robotcar_report_pack_motor_pwm(const int16_t pwm[4], uint8_t *out,
				   size_t out_size);

#endif
