#ifndef ROBOTCAR_PID_H
#define ROBOTCAR_PID_H

#include <stdint.h>

#define ROBOTCAR_PID_DEF_KP 0.8f
#define ROBOTCAR_PID_DEF_KI 0.06f
#define ROBOTCAR_PID_DEF_KD 0.5f

#define ROBOTCAR_PID_SUNRISE_KP 1.0f
#define ROBOTCAR_PID_SUNRISE_KI 0.02f
#define ROBOTCAR_PID_SUNRISE_KD 0.1f

#define ROBOTCAR_PID_YAW_DEF_KP 0.4f
#define ROBOTCAR_PID_YAW_DEF_KI 0.0f
#define ROBOTCAR_PID_YAW_DEF_KD 0.1f

#define ROBOTCAR_PID_OUTPUT_LIMIT_NORMAL 2000.0f
#define ROBOTCAR_PID_OUTPUT_LIMIT_SUNRISE 1600.0f
#define ROBOTCAR_PID_POSITION_DEADBAND 40.0f
#define ROBOTCAR_PID_INTEGRAL_WINDOW 1500.0f
#define ROBOTCAR_PID_INTEGRAL_LIMIT 4000.0f

struct robotcar_pid {
	float target;
	float output;
	float pwm_output;
	float kp;
	float ki;
	float kd;
	float err;
	float err_last;
	float err_next;
	float integral;
};

void robotcar_pid_init(struct robotcar_pid *pid, float kp, float ki, float kd);
void robotcar_pid_reset(struct robotcar_pid *pid);
void robotcar_pid_set_gains(struct robotcar_pid *pid, float kp, float ki, float kd);
void robotcar_pid_set_target(struct robotcar_pid *pid, float target);
float robotcar_pid_incremental_update(struct robotcar_pid *pid, float actual,
				      float output_limit);
float robotcar_pid_position_update(struct robotcar_pid *pid, float actual);
float robotcar_pid_clamp(float value, float min_value, float max_value);

#endif
