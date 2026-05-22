#include "robotcar/pid.h"

#include <stddef.h>

void robotcar_pid_init(struct robotcar_pid *pid, float kp, float ki, float kd)
{
	if (pid == NULL) {
		return;
	}

	*pid = (struct robotcar_pid){
		.kp = kp,
		.ki = ki,
		.kd = kd,
	};
}

void robotcar_pid_reset(struct robotcar_pid *pid)
{
	if (pid == NULL) {
		return;
	}

	pid->output = 0.0f;
	pid->pwm_output = 0.0f;
	pid->err = 0.0f;
	pid->err_last = 0.0f;
	pid->err_next = 0.0f;
	pid->integral = 0.0f;
}

void robotcar_pid_set_gains(struct robotcar_pid *pid, float kp, float ki, float kd)
{
	if (pid == NULL) {
		return;
	}

	pid->kp = kp;
	pid->ki = ki;
	pid->kd = kd;
}

void robotcar_pid_set_target(struct robotcar_pid *pid, float target)
{
	if (pid == NULL) {
		return;
	}

	pid->target = target;
}

float robotcar_pid_incremental_update(struct robotcar_pid *pid, float actual,
				      float output_limit)
{
	if (pid == NULL) {
		return 0.0f;
	}
	if (output_limit < 0.0f) {
		output_limit = -output_limit;
	}

	pid->err = pid->target - actual;
	pid->pwm_output +=
		pid->kp * (pid->err - pid->err_next) + pid->ki * pid->err +
		pid->kd * (pid->err - 2.0f * pid->err_next + pid->err_last);
	pid->err_last = pid->err_next;
	pid->err_next = pid->err;
	pid->pwm_output =
		robotcar_pid_clamp(pid->pwm_output, -output_limit, output_limit);

	return pid->pwm_output;
}

float robotcar_pid_position_update(struct robotcar_pid *pid, float actual)
{
	if (pid == NULL) {
		return 0.0f;
	}

	pid->err = pid->target - actual;
	if ((pid->err >= -ROBOTCAR_PID_POSITION_DEADBAND) &&
	    (pid->err <= ROBOTCAR_PID_POSITION_DEADBAND)) {
		pid->err = 0.0f;
		pid->integral = 0.0f;
	}

	if ((pid->err > -ROBOTCAR_PID_INTEGRAL_WINDOW) &&
	    (pid->err < ROBOTCAR_PID_INTEGRAL_WINDOW)) {
		pid->integral += pid->err;
		pid->integral = robotcar_pid_clamp(pid->integral,
						   -ROBOTCAR_PID_INTEGRAL_LIMIT,
						   ROBOTCAR_PID_INTEGRAL_LIMIT);
	}

	pid->output = pid->kp * pid->err + pid->ki * pid->integral +
		      pid->kd * (pid->err - pid->err_last);
	pid->err_last = pid->err;

	return pid->output;
}

float robotcar_pid_clamp(float value, float min_value, float max_value)
{
	if (min_value > max_value) {
		const float tmp = min_value;

		min_value = max_value;
		max_value = tmp;
	}

	if (value > max_value) {
		return max_value;
	}
	if (value < min_value) {
		return min_value;
	}
	return value;
}
