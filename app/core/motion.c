#include "robotcar/motion.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>

#define DEG_TO_RAD 0.0174532925f
#define RAD_TO_DEG 57.2957795f

static float clamp_float(float value, float limit)
{
	if (limit < 0.0f) {
		limit = -limit;
	}
	if (value > limit) {
		return limit;
	}
	if (value < -limit) {
		return -limit;
	}
	return value;
}

static bool is_mecanum(enum robotcar_car_type car_type)
{
	return (car_type == ROBOTCAR_CAR_MECANUM) ||
	       (car_type == ROBOTCAR_CAR_MECANUM_MAX) ||
	       (car_type == ROBOTCAR_CAR_MECANUM_MINI) ||
	       (car_type == ROBOTCAR_CAR_SUNRISE);
}

static bool is_supported_motion_type(enum robotcar_car_type car_type)
{
	return is_mecanum(car_type) || (car_type == ROBOTCAR_CAR_FOURWHEEL) ||
	       (car_type == ROBOTCAR_CAR_ACKERMAN);
}

static int16_t clamp_i32_to_i16(int32_t value)
{
	if (value > INT16_MAX) {
		return INT16_MAX;
	}
	if (value < INT16_MIN) {
		return INT16_MIN;
	}
	return (int16_t)value;
}

static int16_t car_run_speed_to_motion(enum robotcar_car_type car_type,
				       uint16_t speed)
{
	int16_t scaled = clamp_i32_to_i16((int32_t)speed * 10);

	if ((car_type == ROBOTCAR_CAR_MECANUM_MAX) &&
	    (scaled > (int16_t)ROBOTCAR_X3_PLUS_MAX_SPEED)) {
		scaled = (int16_t)ROBOTCAR_X3_PLUS_MAX_SPEED;
	}
	return scaled;
}

static void clear_output(struct robotcar_motion_output *output)
{
	if (output == NULL) {
		return;
	}

	*output = (struct robotcar_motion_output){ 0 };
}

float robotcar_motion_apb(enum robotcar_car_type car_type)
{
	switch (car_type) {
	case ROBOTCAR_CAR_MECANUM_MAX:
		return ROBOTCAR_MECANUM_MAX_APB;
	case ROBOTCAR_CAR_MECANUM_MINI:
		return ROBOTCAR_MECANUM_MINI_APB;
	case ROBOTCAR_CAR_ACKERMAN:
		return ROBOTCAR_ACKERMAN_WIDTH;
	case ROBOTCAR_CAR_FOURWHEEL:
		return ROBOTCAR_FOURWHEEL_APB;
	case ROBOTCAR_CAR_SUNRISE:
		return ROBOTCAR_MECANUM_SUNRISE_APB;
	case ROBOTCAR_CAR_MECANUM:
	case ROBOTCAR_CAR_TYPE_NONE:
	default:
		return ROBOTCAR_MECANUM_APB;
	}
}

float robotcar_motion_circle_mm(enum robotcar_car_type car_type)
{
	switch (car_type) {
	case ROBOTCAR_CAR_MECANUM_MAX:
		return ROBOTCAR_MECANUM_MAX_CIRCLE_MM;
	case ROBOTCAR_CAR_ACKERMAN:
		return ROBOTCAR_ACKERMAN_CIRCLE_MM;
	case ROBOTCAR_CAR_FOURWHEEL:
		return ROBOTCAR_FOURWHEEL_CIRCLE_MM;
	case ROBOTCAR_CAR_MECANUM:
	case ROBOTCAR_CAR_MECANUM_MINI:
	case ROBOTCAR_CAR_SUNRISE:
	case ROBOTCAR_CAR_TYPE_NONE:
	default:
		return ROBOTCAR_MECANUM_CIRCLE_MM;
	}
}

float robotcar_motion_encoder_pulses(enum robotcar_car_type car_type)
{
	switch (car_type) {
	case ROBOTCAR_CAR_MECANUM_MAX:
		return ROBOTCAR_ENCODER_CIRCLE_205;
	case ROBOTCAR_CAR_ACKERMAN:
		return ROBOTCAR_ENCODER_CIRCLE_550;
	case ROBOTCAR_CAR_SUNRISE:
		return ROBOTCAR_ENCODER_CIRCLE_450;
	case ROBOTCAR_CAR_MECANUM:
	case ROBOTCAR_CAR_MECANUM_MINI:
	case ROBOTCAR_CAR_FOURWHEEL:
	case ROBOTCAR_CAR_TYPE_NONE:
	default:
		return ROBOTCAR_ENCODER_CIRCLE_330;
	}
}

int robotcar_motion_compute_wheel_speeds(enum robotcar_car_type car_type,
					 struct robotcar_motion_command command,
					 struct robotcar_motion_output *output)
{
	if (output == NULL) {
		return -1;
	}
	clear_output(output);

	if (is_mecanum(car_type)) {
		const float apb = robotcar_motion_apb(car_type);
		const float limit = (car_type == ROBOTCAR_CAR_MECANUM_MAX) ?
					    ROBOTCAR_X3_PLUS_MAX_SPEED :
					    ROBOTCAR_NORMAL_MAX_SPEED;
		const float speed_lr = -(float)command.vy;
		const float speed_fb = (float)command.vx;
		const float speed_spin = (-(float)command.vz / 1000.0f) * apb;

		output->brake =
			(command.vx == 0) && (command.vy == 0) && (command.vz == 0);
		output->wheel[0] = clamp_float(speed_fb + speed_lr + speed_spin, limit);
		output->wheel[1] = clamp_float(speed_fb - speed_lr + speed_spin, limit);
		output->wheel[2] = clamp_float(speed_fb - speed_lr - speed_spin, limit);
		output->wheel[3] = clamp_float(speed_fb + speed_lr - speed_spin, limit);
		return 0;
	}

	if (car_type == ROBOTCAR_CAR_FOURWHEEL) {
		const float speed_fb = (float)command.vx;
		const float speed_spin =
			((float)command.vz / 1000.0f) * robotcar_motion_apb(car_type);

		output->brake = (command.vx == 0) && (command.vz == 0);
		output->wheel[0] =
			clamp_float(speed_fb - speed_spin, ROBOTCAR_NORMAL_MAX_SPEED);
		output->wheel[1] =
			clamp_float(speed_fb - speed_spin, ROBOTCAR_NORMAL_MAX_SPEED);
		output->wheel[2] =
			clamp_float(speed_fb + speed_spin, ROBOTCAR_NORMAL_MAX_SPEED);
		output->wheel[3] =
			clamp_float(speed_fb + speed_spin, ROBOTCAR_NORMAL_MAX_SPEED);
		return 0;
	}

	if (car_type == ROBOTCAR_CAR_ACKERMAN) {
		float steering = 0.0f;
		float angle_rad;
		float factor;
		float left;
		float right;

		if (command.vy != ROBOTCAR_ACKERMAN_KEEP_STEER) {
			steering = clamp_float(-(float)command.vy,
					       ROBOTCAR_ACKERMAN_ANGLE_LIMIT);
		}
		angle_rad = steering * DEG_TO_RAD;
		if ((steering == 0.0f) && (command.vx != 0) && (command.vz != 0)) {
			const float speed_angle = -(float)command.vz / 1000.0f;

			angle_rad = atanf(speed_angle * ROBOTCAR_ACKERMAN_LENGTH /
					  (float)command.vx);
			steering =
				clamp_float(angle_rad * RAD_TO_DEG,
					    ROBOTCAR_ACKERMAN_ANGLE_LIMIT);
			angle_rad = steering * DEG_TO_RAD;
		}

		output->steering_angle = (int16_t)steering;
		if (command.vx == 0) {
			output->brake = true;
			return 0;
		}

		factor = ROBOTCAR_ACKERMAN_WIDTH * tanf(angle_rad) /
			 (2.0f * ROBOTCAR_ACKERMAN_LENGTH);
		left = (float)command.vx * (1.0f + factor);
		right = (float)command.vx * (1.0f - factor);
		output->wheel[1] = clamp_float(left, ROBOTCAR_ACKERMAN_MAX_SPEED);
		output->wheel[3] = clamp_float(right, ROBOTCAR_ACKERMAN_MAX_SPEED);
		return 0;
	}

	return -1;
}

int robotcar_motion_command_from_state(enum robotcar_car_type car_type,
				       enum robotcar_motion_state state,
				       uint16_t speed,
				       struct robotcar_motion_command *command)
{
	int16_t scaled;

	if ((command == NULL) || !is_supported_motion_type(car_type) ||
	    (state >= ROBOTCAR_MOTION_MAX_STATE)) {
		return -1;
	}

	*command = (struct robotcar_motion_command){ 0 };
	if ((state == ROBOTCAR_MOTION_STOP) ||
	    (state == ROBOTCAR_MOTION_BRAKE)) {
		return 0;
	}

	scaled = car_run_speed_to_motion(car_type, speed);
	if (is_mecanum(car_type)) {
		switch (state) {
		case ROBOTCAR_MOTION_RUN:
			command->vx = scaled;
			return 0;
		case ROBOTCAR_MOTION_BACK:
			command->vx = -scaled;
			return 0;
		case ROBOTCAR_MOTION_LEFT:
			command->vy = scaled;
			return 0;
		case ROBOTCAR_MOTION_RIGHT:
			command->vy = -scaled;
			return 0;
		case ROBOTCAR_MOTION_SPIN_LEFT:
			command->vz = clamp_i32_to_i16((int32_t)scaled * 5);
			return 0;
		case ROBOTCAR_MOTION_SPIN_RIGHT:
			command->vz = clamp_i32_to_i16((int32_t)scaled * -5);
			return 0;
		default:
			return -1;
		}
	}

	if (car_type == ROBOTCAR_CAR_FOURWHEEL) {
		switch (state) {
		case ROBOTCAR_MOTION_RUN:
			command->vx = scaled;
			return 0;
		case ROBOTCAR_MOTION_BACK:
			command->vx = -scaled;
			return 0;
		case ROBOTCAR_MOTION_LEFT:
			command->vx = scaled / 2;
			command->vz = clamp_i32_to_i16((int32_t)scaled * 2);
			return 0;
		case ROBOTCAR_MOTION_RIGHT:
			command->vx = scaled / 2;
			command->vz = clamp_i32_to_i16((int32_t)scaled * -2);
			return 0;
		case ROBOTCAR_MOTION_SPIN_LEFT:
			command->vz = clamp_i32_to_i16((int32_t)scaled * 5);
			return 0;
		case ROBOTCAR_MOTION_SPIN_RIGHT:
			command->vz = clamp_i32_to_i16((int32_t)scaled * -5);
			return 0;
		default:
			return -1;
		}
	}

	if (car_type == ROBOTCAR_CAR_ACKERMAN) {
		switch (state) {
		case ROBOTCAR_MOTION_RUN:
			command->vx = scaled;
			command->vy = ROBOTCAR_ACKERMAN_KEEP_STEER;
			return 0;
		case ROBOTCAR_MOTION_BACK:
			command->vx = -scaled;
			command->vy = ROBOTCAR_ACKERMAN_KEEP_STEER;
			return 0;
		case ROBOTCAR_MOTION_LEFT:
			command->vx = scaled;
			command->vy = 25;
			return 0;
		case ROBOTCAR_MOTION_RIGHT:
			command->vx = scaled;
			command->vy = -25;
			return 0;
		case ROBOTCAR_MOTION_SPIN_LEFT:
			command->vx = scaled;
			command->vy = 45;
			return 0;
		case ROBOTCAR_MOTION_SPIN_RIGHT:
			command->vx = scaled;
			command->vy = -45;
			return 0;
		default:
			return -1;
		}
	}

	return -1;
}

int robotcar_motion_estimate_odometry(enum robotcar_car_type car_type,
				      const float wheel[ROBOTCAR_MOTION_MOTOR_COUNT],
				      int16_t steering_angle,
				      struct robotcar_motion_odometry *odometry)
{
	if ((wheel == NULL) || (odometry == NULL)) {
		return -1;
	}

	*odometry = (struct robotcar_motion_odometry){ 0 };
	if (is_mecanum(car_type)) {
		const float apb = robotcar_motion_apb(car_type);

		odometry->vx = (wheel[0] + wheel[1] + wheel[2] + wheel[3]) / 4.0f;
		odometry->vy =
			-(wheel[0] - wheel[1] - wheel[2] + wheel[3]) / 4.0f;
		odometry->vz =
			-(wheel[0] + wheel[1] - wheel[2] - wheel[3]) / 4.0f / apb *
			1000.0f;
		return 0;
	}

	if (car_type == ROBOTCAR_CAR_FOURWHEEL) {
		const float apb = robotcar_motion_apb(car_type);

		odometry->vx = (wheel[0] + wheel[1] + wheel[2] + wheel[3]) / 4.0f;
		odometry->vy = 0.0f;
		odometry->vz =
			-(wheel[0] + wheel[1] - wheel[2] - wheel[3]) / 4.0f / apb *
			1000.0f;
		return 0;
	}

	if (car_type == ROBOTCAR_CAR_ACKERMAN) {
		odometry->vx = (wheel[1] + wheel[3]) / 2.0f;
		odometry->vy = -(float)steering_angle;
		odometry->vz =
			-(wheel[1] - wheel[3]) * 1000.0f / robotcar_motion_apb(car_type);
		return 0;
	}

	return -1;
}

int robotcar_motion_encoder_offsets_to_speed(enum robotcar_car_type car_type,
					     const int32_t offsets[ROBOTCAR_MOTION_MOTOR_COUNT],
					     float interval_hz,
					     float wheel_mm_s[ROBOTCAR_MOTION_MOTOR_COUNT])
{
	if ((offsets == NULL) || (wheel_mm_s == NULL) || (interval_hz <= 0.0f)) {
		return -1;
	}

	const float circle_mm = robotcar_motion_circle_mm(car_type);
	const float circle_pulses = robotcar_motion_encoder_pulses(car_type);

	if (circle_pulses <= 0.0f) {
		return -1;
	}

	for (size_t i = 0; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
		wheel_mm_s[i] = (float)offsets[i] * interval_hz * circle_mm /
				circle_pulses;
	}

	return 0;
}
