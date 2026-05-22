#ifndef ROBOTCAR_SETTINGS_H
#define ROBOTCAR_SETTINGS_H

#include <stdbool.h>
#include <stdint.h>

#include "robotcar/bus_servo.h"
#include "robotcar/motion.h"
#include "robotcar/pid.h"

#define ROBOTCAR_SETTINGS_VERSION 1u
#define ROBOTCAR_FLASH_RESET_OK 0xaa55u
#define ROBOTCAR_ACKERMAN_DEFAULT_ANGLE 90u
#define ROBOTCAR_DEFAULT_CAR_TYPE ROBOTCAR_CAR_SUNRISE

struct robotcar_pid_gains {
	float kp;
	float ki;
	float kd;
};

struct robotcar_settings {
	uint16_t version;
	enum robotcar_car_type car_type;
	bool auto_report;
	struct robotcar_pid_gains motor_pid;
	struct robotcar_pid_gains yaw_pid;
	uint16_t arm_median[ROBOTCAR_BUS_SERVO_MAX_COUNT];
	uint16_t ackerman_default_angle;
	uint8_t test_mode;
};

void robotcar_settings_defaults(struct robotcar_settings *settings);
bool robotcar_settings_valid_car_type(enum robotcar_car_type car_type);
void robotcar_settings_sanitize(struct robotcar_settings *settings);
void robotcar_settings_apply_car_type(struct robotcar_settings *settings,
				      enum robotcar_car_type car_type);
uint16_t robotcar_settings_encode_gain(float gain);
float robotcar_settings_decode_gain(uint16_t encoded);

#endif
