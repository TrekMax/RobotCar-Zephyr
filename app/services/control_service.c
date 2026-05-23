#include "robotcar/control_service.h"

#include <stddef.h>

static float clamp_to_target_direction(float pwm, float target)
{
	if (target > 0.0f) {
		return pwm < 0.0f ? 0.0f : pwm;
	}
	if (target < 0.0f) {
		return pwm > 0.0f ? 0.0f : pwm;
	}
	return 0.0f;
}

void robotcar_control_service_init(struct robotcar_control_service *service,
				   const struct robotcar_settings *settings)
{
	struct robotcar_settings local_settings;

	if (service == NULL) {
		return;
	}
	if (settings == NULL) {
		robotcar_settings_defaults(&local_settings);
		settings = &local_settings;
	}

	*service = (struct robotcar_control_service){
		.car_type = settings->car_type,
	};
	for (size_t i = 0; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
		robotcar_pid_init(&service->motor_pid[i], settings->motor_pid.kp,
				  settings->motor_pid.ki, settings->motor_pid.kd);
	}
}

int robotcar_control_service_set_motion(
	struct robotcar_control_service *service,
	struct robotcar_motion_command command)
{
	if (service == NULL) {
		return -1;
	}

	struct robotcar_motion_output output;

	if (robotcar_motion_compute_wheel_speeds(service->car_type, command,
						&output) != 0) {
		return -1;
	}
	return robotcar_control_service_set_wheel_targets(service, output.wheel);
}

int robotcar_control_service_set_wheel_targets(
	struct robotcar_control_service *service,
	const float wheel_target[ROBOTCAR_MOTION_MOTOR_COUNT])
{
	if ((service == NULL) || (wheel_target == NULL)) {
		return -1;
	}

	for (size_t i = 0; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
		service->wheel_target[i] = wheel_target[i];
		robotcar_pid_set_target(&service->motor_pid[i], wheel_target[i]);
	}
	return 0;
}

int robotcar_control_service_update_from_encoders(
	struct robotcar_control_service *service,
	const int32_t offsets[ROBOTCAR_MOTION_MOTOR_COUNT], float interval_hz,
	int16_t pwm_output[ROBOTCAR_MOTION_MOTOR_COUNT])
{
	if ((service == NULL) || (offsets == NULL) || (pwm_output == NULL)) {
		return -1;
	}

	if (robotcar_motion_encoder_offsets_to_speed(service->car_type, offsets,
						    interval_hz,
						    service->wheel_speed) != 0) {
		return -1;
	}

	const float limit = (service->car_type == ROBOTCAR_CAR_SUNRISE) ?
				    ROBOTCAR_PID_OUTPUT_LIMIT_SUNRISE :
				    ROBOTCAR_PID_OUTPUT_LIMIT_NORMAL;

	for (size_t i = 0; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
		float pwm = robotcar_pid_incremental_update(
			&service->motor_pid[i], service->wheel_speed[i], limit);

		pwm = clamp_to_target_direction(pwm, service->wheel_target[i]);
		service->pwm_output[i] = (int16_t)pwm;
		pwm_output[i] = service->pwm_output[i];
	}

	return 0;
}
