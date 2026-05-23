#include <zephyr/ztest.h>

#include "robotcar/motion.h"

#define EPSILON 0.01f

static void assert_wheel(const struct robotcar_motion_output *output, float m1,
			 float m2, float m3, float m4)
{
	zassert_within(output->wheel[0], m1, EPSILON);
	zassert_within(output->wheel[1], m2, EPSILON);
	zassert_within(output->wheel[2], m3, EPSILON);
	zassert_within(output->wheel[3], m4, EPSILON);
}

ZTEST(motion, test_mecanum_forward_and_strafe_match_legacy_layout)
{
	struct robotcar_motion_output output;

	zassert_ok(robotcar_motion_compute_wheel_speeds(
		ROBOTCAR_CAR_MECANUM, (struct robotcar_motion_command){ .vx = 500 },
		&output));
	assert_wheel(&output, 500.0f, 500.0f, 500.0f, 500.0f);

	zassert_ok(robotcar_motion_compute_wheel_speeds(
		ROBOTCAR_CAR_MECANUM, (struct robotcar_motion_command){ .vy = 100 },
		&output));
	assert_wheel(&output, -100.0f, 100.0f, 100.0f, -100.0f);
}

ZTEST(motion, test_mecanum_spin_uses_apb_and_x3_plus_clamps)
{
	struct robotcar_motion_output output;

	zassert_ok(robotcar_motion_compute_wheel_speeds(
		ROBOTCAR_CAR_MECANUM, (struct robotcar_motion_command){ .vz = 1000 },
		&output));
	assert_wheel(&output, -ROBOTCAR_MECANUM_APB, -ROBOTCAR_MECANUM_APB,
		     ROBOTCAR_MECANUM_APB, ROBOTCAR_MECANUM_APB);

	zassert_ok(robotcar_motion_compute_wheel_speeds(
		ROBOTCAR_CAR_MECANUM_MAX,
		(struct robotcar_motion_command){ .vx = 900 }, &output));
	assert_wheel(&output, ROBOTCAR_X3_PLUS_MAX_SPEED,
		     ROBOTCAR_X3_PLUS_MAX_SPEED, ROBOTCAR_X3_PLUS_MAX_SPEED,
		     ROBOTCAR_X3_PLUS_MAX_SPEED);
}

ZTEST(motion, test_fourwheel_ignores_lateral_speed_and_spins)
{
	struct robotcar_motion_output output;

	zassert_ok(robotcar_motion_compute_wheel_speeds(
		ROBOTCAR_CAR_FOURWHEEL,
		(struct robotcar_motion_command){ .vx = 500, .vy = 200 },
		&output));
	assert_wheel(&output, 500.0f, 500.0f, 500.0f, 500.0f);

	zassert_ok(robotcar_motion_compute_wheel_speeds(
		ROBOTCAR_CAR_FOURWHEEL,
		(struct robotcar_motion_command){ .vz = 1000 }, &output));
	assert_wheel(&output, -ROBOTCAR_FOURWHEEL_APB, -ROBOTCAR_FOURWHEEL_APB,
		     ROBOTCAR_FOURWHEEL_APB, ROBOTCAR_FOURWHEEL_APB);
}

ZTEST(motion, test_ackerman_direct_steer_sets_rear_wheel_speeds)
{
	struct robotcar_motion_output output;

	zassert_ok(robotcar_motion_compute_wheel_speeds(
		ROBOTCAR_CAR_ACKERMAN,
		(struct robotcar_motion_command){ .vx = 1000, .vy = 25 },
		&output));

	zassert_equal(output.steering_angle, -25);
	zassert_within(output.wheel[0], 0.0f, EPSILON);
	zassert_within(output.wheel[2], 0.0f, EPSILON);
	zassert_true(output.wheel[1] < output.wheel[3]);
}

ZTEST(motion, test_car_run_state_maps_sunrise_legacy_speed)
{
	struct robotcar_motion_command command;

	zassert_ok(robotcar_motion_command_from_state(
		ROBOTCAR_CAR_SUNRISE, ROBOTCAR_MOTION_RUN, 42u, &command));
	zassert_equal(command.vx, 420);
	zassert_equal(command.vy, 0);
	zassert_equal(command.vz, 0);

	zassert_ok(robotcar_motion_command_from_state(
		ROBOTCAR_CAR_SUNRISE, ROBOTCAR_MOTION_LEFT, 50u, &command));
	zassert_equal(command.vx, 0);
	zassert_equal(command.vy, 500);
	zassert_equal(command.vz, 0);

	zassert_ok(robotcar_motion_command_from_state(
		ROBOTCAR_CAR_SUNRISE, ROBOTCAR_MOTION_SPIN_LEFT, 20u, &command));
	zassert_equal(command.vx, 0);
	zassert_equal(command.vy, 0);
	zassert_equal(command.vz, 1000);
}

ZTEST(motion, test_car_run_state_maps_fourwheel_turning)
{
	struct robotcar_motion_command command;

	zassert_ok(robotcar_motion_command_from_state(
		ROBOTCAR_CAR_FOURWHEEL, ROBOTCAR_MOTION_LEFT, 40u, &command));
	zassert_equal(command.vx, 200);
	zassert_equal(command.vy, 0);
	zassert_equal(command.vz, 800);

	zassert_ok(robotcar_motion_command_from_state(
		ROBOTCAR_CAR_FOURWHEEL, ROBOTCAR_MOTION_RIGHT, 40u, &command));
	zassert_equal(command.vx, 200);
	zassert_equal(command.vy, 0);
	zassert_equal(command.vz, -800);
}

ZTEST(motion, test_car_run_state_maps_ackerman_steering)
{
	struct robotcar_motion_command command;

	zassert_ok(robotcar_motion_command_from_state(
		ROBOTCAR_CAR_ACKERMAN, ROBOTCAR_MOTION_RUN, 30u, &command));
	zassert_equal(command.vx, 300);
	zassert_equal(command.vy, ROBOTCAR_ACKERMAN_KEEP_STEER);
	zassert_equal(command.vz, 0);

	zassert_ok(robotcar_motion_command_from_state(
		ROBOTCAR_CAR_ACKERMAN, ROBOTCAR_MOTION_LEFT, 30u, &command));
	zassert_equal(command.vx, 300);
	zassert_equal(command.vy, 25);
	zassert_equal(command.vz, 0);

	zassert_ok(robotcar_motion_command_from_state(
		ROBOTCAR_CAR_ACKERMAN, ROBOTCAR_MOTION_SPIN_RIGHT, 30u,
		&command));
	zassert_equal(command.vx, 300);
	zassert_equal(command.vy, -45);
	zassert_equal(command.vz, 0);
}

ZTEST(motion, test_car_run_state_rejects_unknowns_and_stops)
{
	struct robotcar_motion_command command = { .vx = 1, .vy = 2, .vz = 3 };

	zassert_ok(robotcar_motion_command_from_state(
		ROBOTCAR_CAR_SUNRISE, ROBOTCAR_MOTION_BRAKE, 99u, &command));
	zassert_equal(command.vx, 0);
	zassert_equal(command.vy, 0);
	zassert_equal(command.vz, 0);

	zassert_equal(robotcar_motion_command_from_state(
			      ROBOTCAR_CAR_TYPE_NONE, ROBOTCAR_MOTION_RUN, 10u,
			      &command),
		      -1);
	zassert_equal(robotcar_motion_command_from_state(
			      ROBOTCAR_CAR_SUNRISE, ROBOTCAR_MOTION_MAX_STATE,
			      10u, &command),
		      -1);
	zassert_equal(robotcar_motion_command_from_state(
			      ROBOTCAR_CAR_SUNRISE, ROBOTCAR_MOTION_RUN, 10u,
			      NULL),
		      -1);
}

ZTEST(motion, test_odometry_inverse_for_mecanum)
{
	struct robotcar_motion_odometry odometry;
	const float forward[ROBOTCAR_MOTION_MOTOR_COUNT] = {500.0f, 500.0f, 500.0f,
							    500.0f};
	const float left[ROBOTCAR_MOTION_MOTOR_COUNT] = {-100.0f, 100.0f, 100.0f,
							 -100.0f};

	zassert_ok(robotcar_motion_estimate_odometry(ROBOTCAR_CAR_MECANUM, forward,
						    0, &odometry));
	zassert_within(odometry.vx, 500.0f, EPSILON);
	zassert_within(odometry.vy, 0.0f, EPSILON);
	zassert_within(odometry.vz, 0.0f, EPSILON);

	zassert_ok(robotcar_motion_estimate_odometry(ROBOTCAR_CAR_MECANUM, left, 0,
						    &odometry));
	zassert_within(odometry.vx, 0.0f, EPSILON);
	zassert_within(odometry.vy, 100.0f, EPSILON);
	zassert_within(odometry.vz, 0.0f, EPSILON);
}

ZTEST(motion, test_encoder_offsets_convert_to_mm_per_second)
{
	float speed[ROBOTCAR_MOTION_MOTOR_COUNT];
	const int32_t offsets[ROBOTCAR_MOTION_MOTOR_COUNT] = {132, 0, -132, 0};

	zassert_ok(robotcar_motion_encoder_offsets_to_speed(
		ROBOTCAR_CAR_MECANUM, offsets, 100.0f, speed));

	zassert_within(speed[0], 2042.03f, EPSILON);
	zassert_within(speed[1], 0.0f, EPSILON);
	zassert_within(speed[2], -2042.03f, EPSILON);
}

ZTEST_SUITE(motion, NULL, NULL, NULL, NULL, NULL);
