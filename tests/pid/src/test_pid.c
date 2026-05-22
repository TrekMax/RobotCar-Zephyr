#include <zephyr/ztest.h>

#include "robotcar/pid.h"

#define EPSILON 0.001f

ZTEST(pid, test_init_sets_default_motor_gains)
{
	struct robotcar_pid pid;

	robotcar_pid_init(&pid, ROBOTCAR_PID_DEF_KP, ROBOTCAR_PID_DEF_KI,
			  ROBOTCAR_PID_DEF_KD);

	zassert_within(pid.kp, ROBOTCAR_PID_DEF_KP, EPSILON);
	zassert_within(pid.ki, ROBOTCAR_PID_DEF_KI, EPSILON);
	zassert_within(pid.kd, ROBOTCAR_PID_DEF_KD, EPSILON);
	zassert_within(pid.target, 0.0f, EPSILON);
	zassert_within(pid.pwm_output, 0.0f, EPSILON);
	zassert_within(pid.integral, 0.0f, EPSILON);
}

ZTEST(pid, test_incremental_pid_matches_legacy_formula)
{
	struct robotcar_pid pid;

	robotcar_pid_init(&pid, ROBOTCAR_PID_DEF_KP, ROBOTCAR_PID_DEF_KI,
			  ROBOTCAR_PID_DEF_KD);
	robotcar_pid_set_target(&pid, 100.0f);

	const float first = robotcar_pid_incremental_update(
		&pid, 40.0f, ROBOTCAR_PID_OUTPUT_LIMIT_NORMAL);
	const float second = robotcar_pid_incremental_update(
		&pid, 50.0f, ROBOTCAR_PID_OUTPUT_LIMIT_NORMAL);

	zassert_within(first, 81.6f, EPSILON);
	zassert_within(second, 41.6f, EPSILON);
}

ZTEST(pid, test_incremental_pid_clamps_by_car_limit)
{
	struct robotcar_pid pid;

	robotcar_pid_init(&pid, 10.0f, 0.0f, 0.0f);
	robotcar_pid_set_target(&pid, 1000.0f);
	const float output = robotcar_pid_incremental_update(
		&pid, 0.0f, ROBOTCAR_PID_OUTPUT_LIMIT_SUNRISE);

	zassert_within(output, ROBOTCAR_PID_OUTPUT_LIMIT_SUNRISE, EPSILON);
}

ZTEST(pid, test_position_pid_applies_deadband_and_resets_integral)
{
	struct robotcar_pid pid;

	robotcar_pid_init(&pid, 1.0f, 1.0f, 0.0f);
	robotcar_pid_set_target(&pid, 1000.0f);
	(void)robotcar_pid_position_update(&pid, 0.0f);

	robotcar_pid_set_target(&pid, 1020.0f);
	const float output = robotcar_pid_position_update(&pid, 1000.0f);

	zassert_within(output, 0.0f, EPSILON);
	zassert_within(pid.integral, 0.0f, EPSILON);
}

ZTEST(pid, test_position_pid_limits_integral)
{
	struct robotcar_pid pid;

	robotcar_pid_init(&pid, 0.0f, 1.0f, 0.0f);
	robotcar_pid_set_target(&pid, 1000.0f);

	for (int i = 0; i < 10; i++) {
		(void)robotcar_pid_position_update(&pid, 0.0f);
	}

	zassert_within(pid.integral, ROBOTCAR_PID_INTEGRAL_LIMIT, EPSILON);
	zassert_within(pid.output, ROBOTCAR_PID_INTEGRAL_LIMIT, EPSILON);
}

ZTEST_SUITE(pid, NULL, NULL, NULL, NULL, NULL);
