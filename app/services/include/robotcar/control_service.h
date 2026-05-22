#ifndef ROBOTCAR_CONTROL_SERVICE_H
#define ROBOTCAR_CONTROL_SERVICE_H

#include <stdint.h>

#include "robotcar/motion.h"
#include "robotcar/pid.h"
#include "robotcar/settings.h"

struct robotcar_control_service {
	enum robotcar_car_type car_type;
	struct robotcar_pid motor_pid[ROBOTCAR_MOTION_MOTOR_COUNT];
	float wheel_target[ROBOTCAR_MOTION_MOTOR_COUNT];
	float wheel_speed[ROBOTCAR_MOTION_MOTOR_COUNT];
	int16_t pwm_output[ROBOTCAR_MOTION_MOTOR_COUNT];
};

void robotcar_control_service_init(struct robotcar_control_service *service,
				   const struct robotcar_settings *settings);
int robotcar_control_service_set_motion(
	struct robotcar_control_service *service,
	struct robotcar_motion_command command);
int robotcar_control_service_set_wheel_targets(
	struct robotcar_control_service *service,
	const float wheel_target[ROBOTCAR_MOTION_MOTOR_COUNT]);
int robotcar_control_service_update_from_encoders(
	struct robotcar_control_service *service,
	const int32_t offsets[ROBOTCAR_MOTION_MOTOR_COUNT], float interval_hz,
	int16_t pwm_output[ROBOTCAR_MOTION_MOTOR_COUNT]);

#endif
