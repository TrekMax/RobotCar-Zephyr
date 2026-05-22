#include "robotcar/control_service.h"

void robotcar_control_service_init(struct robotcar_control_service *service,
				   const struct robotcar_settings *settings)
{
	(void)service;
	(void)settings;
}

int robotcar_control_service_set_motion(
	struct robotcar_control_service *service,
	struct robotcar_motion_command command)
{
	(void)service;
	(void)command;
	return -1;
}

int robotcar_control_service_set_wheel_targets(
	struct robotcar_control_service *service,
	const float wheel_target[ROBOTCAR_MOTION_MOTOR_COUNT])
{
	(void)service;
	(void)wheel_target;
	return -1;
}

int robotcar_control_service_update_from_encoders(
	struct robotcar_control_service *service,
	const int32_t offsets[ROBOTCAR_MOTION_MOTOR_COUNT], float interval_hz,
	int16_t pwm_output[ROBOTCAR_MOTION_MOTOR_COUNT])
{
	(void)service;
	(void)offsets;
	(void)interval_hz;
	(void)pwm_output;
	return -1;
}
