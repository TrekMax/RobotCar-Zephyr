#include "robotcar/control_service.h"

#include <math.h>
#include <stddef.h>

#define ROBOTCAR_CONTROL_YAW_OUTPUT_LIMIT_RAD 0.5235987756f
#define ROBOTCAR_CONTROL_TWO_PI 6.2831853072f
#define ROBOTCAR_CONTROL_PI 3.1415926536f

static bool car_type_supports_yaw_adjust(enum robotcar_car_type car_type)
{
	return (car_type == ROBOTCAR_CAR_MECANUM) ||
	       (car_type == ROBOTCAR_CAR_MECANUM_MAX) ||
	       (car_type == ROBOTCAR_CAR_MECANUM_MINI) ||
	       (car_type == ROBOTCAR_CAR_FOURWHEEL) ||
	       (car_type == ROBOTCAR_CAR_SUNRISE);
}

static float wrap_pi(float value)
{
	while (value > ROBOTCAR_CONTROL_PI) {
		value -= ROBOTCAR_CONTROL_TWO_PI;
	}
	while (value < -ROBOTCAR_CONTROL_PI) {
		value += ROBOTCAR_CONTROL_TWO_PI;
	}
	return value;
}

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

static float target_limit(enum robotcar_car_type car_type)
{
	return (car_type == ROBOTCAR_CAR_MECANUM_MAX) ?
		       ROBOTCAR_X3_PLUS_MAX_SPEED :
		       ROBOTCAR_NORMAL_MAX_SPEED;
}

static float yaw_speed_scale(const struct robotcar_control_service *service)
{
	float scale = 0.0f;

	for (size_t i = 0; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
		const float value = fabsf(service->base_wheel_target[i]);

		if (value > scale) {
			scale = value;
		}
	}
	return scale;
}

static float yaw_pid_update(struct robotcar_pid *pid, float current_yaw_rad)
{
	const float err = wrap_pi(pid->target - current_yaw_rad);
	const float d_err = err - pid->err_last;

	pid->err = err;
	pid->integral += err;
	pid->output = (pid->kp * err) + (pid->ki * pid->integral) + (pid->kd * d_err);
	pid->output = robotcar_pid_clamp(pid->output,
					 -ROBOTCAR_CONTROL_YAW_OUTPUT_LIMIT_RAD,
					 ROBOTCAR_CONTROL_YAW_OUTPUT_LIMIT_RAD);
	pid->err_last = err;
	return pid->output;
}

static int set_wheel_targets(struct robotcar_control_service *service,
			     const float wheel_target[ROBOTCAR_MOTION_MOTOR_COUNT],
			     bool update_base)
{
	if ((service == NULL) || (wheel_target == NULL)) {
		return -1;
	}

	for (size_t i = 0; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
		if (update_base) {
			service->base_wheel_target[i] = wheel_target[i];
		}
		service->wheel_target[i] = wheel_target[i];
		robotcar_pid_set_target(&service->motor_pid[i], wheel_target[i]);
	}
	return 0;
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
	robotcar_pid_init(&service->yaw_pid, settings->yaw_pid.kp,
			  settings->yaw_pid.ki, settings->yaw_pid.kd);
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
	service->motion_command = command;
	service->yaw_adjust_enabled = false;
	return set_wheel_targets(service, output.wheel, true);
}

int robotcar_control_service_set_wheel_targets(
	struct robotcar_control_service *service,
	const float wheel_target[ROBOTCAR_MOTION_MOTOR_COUNT])
{
	if (service == NULL) {
		return -1;
	}
	service->yaw_adjust_enabled = false;
	service->motion_command = (struct robotcar_motion_command){ 0 };
	return set_wheel_targets(service, wheel_target, true);
}

int robotcar_control_service_set_yaw_adjust(
	struct robotcar_control_service *service, bool enabled, float current_yaw_rad)
{
	if (service == NULL) {
		return -1;
	}

	service->yaw_adjust_enabled = enabled;
	robotcar_pid_reset(&service->yaw_pid);
	robotcar_pid_set_target(&service->yaw_pid, current_yaw_rad);
	if (!enabled) {
		return set_wheel_targets(service, service->base_wheel_target, false);
	}
	return 0;
}

int robotcar_control_service_update_yaw_adjust(
	struct robotcar_control_service *service, float current_yaw_rad)
{
	float adjusted[ROBOTCAR_MOTION_MOTOR_COUNT];

	if (service == NULL) {
		return -1;
	}
	if (!service->yaw_adjust_enabled) {
		return 0;
	}
	if (!car_type_supports_yaw_adjust(service->car_type) ||
	    (service->motion_command.vz != 0)) {
		return -1;
	}

	const float scale = yaw_speed_scale(service);

	if (scale <= 0.0f) {
		return -1;
	}

	const float offset = yaw_pid_update(&service->yaw_pid, current_yaw_rad) * scale;
	const float limit = target_limit(service->car_type);

	adjusted[0] = robotcar_pid_clamp(service->base_wheel_target[0] - offset,
					 -limit, limit);
	adjusted[1] = robotcar_pid_clamp(service->base_wheel_target[1] - offset,
					 -limit, limit);
	adjusted[2] = robotcar_pid_clamp(service->base_wheel_target[2] + offset,
					 -limit, limit);
	adjusted[3] = robotcar_pid_clamp(service->base_wheel_target[3] + offset,
					 -limit, limit);

	return set_wheel_targets(service, adjusted, false);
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
