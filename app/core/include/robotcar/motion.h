#ifndef ROBOTCAR_MOTION_H
#define ROBOTCAR_MOTION_H

#include <stdbool.h>
#include <stdint.h>

#define ROBOTCAR_MOTION_MOTOR_COUNT 4

#define ROBOTCAR_ENCODER_CIRCLE_205 2464.0f
#define ROBOTCAR_ENCODER_CIRCLE_330 1320.0f
#define ROBOTCAR_ENCODER_CIRCLE_450 1040.0f
#define ROBOTCAR_ENCODER_CIRCLE_550 836.0f

#define ROBOTCAR_MECANUM_APB 164.555f
#define ROBOTCAR_MECANUM_MAX_APB 214.1f
#define ROBOTCAR_MECANUM_MINI_APB 174.5f
#define ROBOTCAR_MECANUM_SUNRISE_APB 143.68f
#define ROBOTCAR_FOURWHEEL_APB 164.555f

#define ROBOTCAR_MECANUM_CIRCLE_MM 204.203f
#define ROBOTCAR_MECANUM_MAX_CIRCLE_MM 251.327f
#define ROBOTCAR_FOURWHEEL_CIRCLE_MM 215.2f
#define ROBOTCAR_ACKERMAN_CIRCLE_MM 215.2f

#define ROBOTCAR_X3_PLUS_MAX_SPEED 700.0f
#define ROBOTCAR_NORMAL_MAX_SPEED 1000.0f
#define ROBOTCAR_ACKERMAN_MAX_SPEED 2000.0f

#define ROBOTCAR_ACKERMAN_WIDTH 191.10f
#define ROBOTCAR_ACKERMAN_LENGTH 235.37f
#define ROBOTCAR_ACKERMAN_ANGLE_LIMIT 45.0f
#define ROBOTCAR_ACKERMAN_KEEP_STEER 0xff

enum robotcar_car_type {
	ROBOTCAR_CAR_TYPE_NONE = 0x00,
	ROBOTCAR_CAR_MECANUM = 0x01,
	ROBOTCAR_CAR_MECANUM_MAX = 0x02,
	ROBOTCAR_CAR_MECANUM_MINI = 0x03,
	ROBOTCAR_CAR_FOURWHEEL = 0x04,
	ROBOTCAR_CAR_ACKERMAN = 0x05,
	ROBOTCAR_CAR_SUNRISE = 0x06,
};

enum robotcar_motion_state {
	ROBOTCAR_MOTION_STOP = 0u,
	ROBOTCAR_MOTION_RUN = 1u,
	ROBOTCAR_MOTION_BACK = 2u,
	ROBOTCAR_MOTION_LEFT = 3u,
	ROBOTCAR_MOTION_RIGHT = 4u,
	ROBOTCAR_MOTION_SPIN_LEFT = 5u,
	ROBOTCAR_MOTION_SPIN_RIGHT = 6u,
	ROBOTCAR_MOTION_BRAKE = 7u,
	ROBOTCAR_MOTION_MAX_STATE = 8u,
};

struct robotcar_motion_command {
	int16_t vx;
	int16_t vy;
	int16_t vz;
};

struct robotcar_motion_output {
	float wheel[ROBOTCAR_MOTION_MOTOR_COUNT];
	int16_t steering_angle;
	bool brake;
};

struct robotcar_motion_odometry {
	float vx;
	float vy;
	float vz;
};

float robotcar_motion_apb(enum robotcar_car_type car_type);
float robotcar_motion_circle_mm(enum robotcar_car_type car_type);
float robotcar_motion_encoder_pulses(enum robotcar_car_type car_type);
int robotcar_motion_compute_wheel_speeds(enum robotcar_car_type car_type,
					 struct robotcar_motion_command command,
					 struct robotcar_motion_output *output);
int robotcar_motion_command_from_state(enum robotcar_car_type car_type,
				       enum robotcar_motion_state state,
				       uint16_t speed,
				       struct robotcar_motion_command *command);
int robotcar_motion_estimate_odometry(enum robotcar_car_type car_type,
				      const float wheel[ROBOTCAR_MOTION_MOTOR_COUNT],
				      int16_t steering_angle,
				      struct robotcar_motion_odometry *odometry);
int robotcar_motion_encoder_offsets_to_speed(enum robotcar_car_type car_type,
					     const int32_t offsets[ROBOTCAR_MOTION_MOTOR_COUNT],
					     float interval_hz,
					     float wheel_mm_s[ROBOTCAR_MOTION_MOTOR_COUNT]);

#endif
