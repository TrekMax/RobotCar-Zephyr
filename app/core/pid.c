#include "robotcar/pid.h"

void robotcar_pid_init(struct robotcar_pid *pid, float kp, float ki, float kd)
{
	(void)pid;
	(void)kp;
	(void)ki;
	(void)kd;
}

void robotcar_pid_reset(struct robotcar_pid *pid)
{
	(void)pid;
}

void robotcar_pid_set_gains(struct robotcar_pid *pid, float kp, float ki, float kd)
{
	(void)pid;
	(void)kp;
	(void)ki;
	(void)kd;
}

void robotcar_pid_set_target(struct robotcar_pid *pid, float target)
{
	(void)pid;
	(void)target;
}

float robotcar_pid_incremental_update(struct robotcar_pid *pid, float actual,
				      float output_limit)
{
	(void)pid;
	(void)actual;
	(void)output_limit;
	return 0.0f;
}

float robotcar_pid_position_update(struct robotcar_pid *pid, float actual)
{
	(void)pid;
	(void)actual;
	return 0.0f;
}

float robotcar_pid_clamp(float value, float min_value, float max_value)
{
	(void)min_value;
	(void)max_value;
	return value;
}
