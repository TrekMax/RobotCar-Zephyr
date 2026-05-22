#include "robotcar/motion.h"

float robotcar_motion_apb(enum robotcar_car_type car_type)
{
	(void)car_type;
	return 0.0f;
}

float robotcar_motion_circle_mm(enum robotcar_car_type car_type)
{
	(void)car_type;
	return 0.0f;
}

float robotcar_motion_encoder_pulses(enum robotcar_car_type car_type)
{
	(void)car_type;
	return 0.0f;
}

int robotcar_motion_compute_wheel_speeds(enum robotcar_car_type car_type,
					 struct robotcar_motion_command command,
					 struct robotcar_motion_output *output)
{
	(void)car_type;
	(void)command;
	(void)output;
	return -1;
}

int robotcar_motion_estimate_odometry(enum robotcar_car_type car_type,
				      const float wheel[ROBOTCAR_MOTION_MOTOR_COUNT],
				      int16_t steering_angle,
				      struct robotcar_motion_odometry *odometry)
{
	(void)car_type;
	(void)wheel;
	(void)steering_angle;
	(void)odometry;
	return -1;
}

int robotcar_motion_encoder_offsets_to_speed(enum robotcar_car_type car_type,
					     const int32_t offsets[ROBOTCAR_MOTION_MOTOR_COUNT],
					     float interval_hz,
					     float wheel_mm_s[ROBOTCAR_MOTION_MOTOR_COUNT])
{
	(void)car_type;
	(void)offsets;
	(void)interval_hz;
	(void)wheel_mm_s;
	return -1;
}
