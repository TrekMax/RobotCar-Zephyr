#include <zephyr/ztest.h>

#include "robotcar/motor_pwm.h"

ZTEST(motor_pwm, test_positive_command_drives_forward_channel)
{
	const struct robotcar_motor_pwm_pair pair = robotcar_motor_pwm_split(1200);

	zassert_equal(pair.forward, 1200);
	zassert_equal(pair.reverse, 0);
}

ZTEST(motor_pwm, test_negative_command_drives_reverse_channel)
{
	const struct robotcar_motor_pwm_pair pair = robotcar_motor_pwm_split(-800);

	zassert_equal(pair.forward, 0);
	zassert_equal(pair.reverse, 800);
}

ZTEST(motor_pwm, test_command_is_clamped_to_period)
{
	struct robotcar_motor_pwm_pair pair = robotcar_motor_pwm_split(5000);

	zassert_equal(pair.forward, ROBOTCAR_MOTOR_PWM_MAX_PULSE);
	zassert_equal(pair.reverse, 0);

	pair = robotcar_motor_pwm_split(-5000);
	zassert_equal(pair.forward, 0);
	zassert_equal(pair.reverse, ROBOTCAR_MOTOR_PWM_MAX_PULSE);
}

ZTEST(motor_pwm, test_legacy_m1_m2_direction_is_inverted)
{
	struct robotcar_motor_pwm_pair pair =
		robotcar_motor_pwm_split_for_motor(0, 1000);

	zassert_equal(pair.forward, 0);
	zassert_equal(pair.reverse, 1000);

	pair = robotcar_motor_pwm_split_for_motor(1, -1000);
	zassert_equal(pair.forward, 1000);
	zassert_equal(pair.reverse, 0);

	pair = robotcar_motor_pwm_split_for_motor(2, 1000);
	zassert_equal(pair.forward, 1000);
	zassert_equal(pair.reverse, 0);

	pair = robotcar_motor_pwm_split_for_motor(3, -1000);
	zassert_equal(pair.forward, 0);
	zassert_equal(pair.reverse, 1000);
}

ZTEST(motor_pwm, test_closed_loop_output_adds_motor_dead_zone)
{
	zassert_equal(robotcar_motor_pwm_apply_dead_zone(ROBOTCAR_CAR_SUNRISE, 0),
		      0);
	zassert_equal(robotcar_motor_pwm_apply_dead_zone(ROBOTCAR_CAR_SUNRISE,
							 100),
		      2100);
	zassert_equal(robotcar_motor_pwm_apply_dead_zone(ROBOTCAR_CAR_SUNRISE,
							 -100),
		      -2100);
	zassert_equal(robotcar_motor_pwm_apply_dead_zone(ROBOTCAR_CAR_MECANUM,
							 100),
		      1700);
}

ZTEST(motor_pwm, test_dead_zone_output_is_clamped_to_period)
{
	zassert_equal(robotcar_motor_pwm_apply_dead_zone(ROBOTCAR_CAR_SUNRISE,
							 5000),
		      ROBOTCAR_MOTOR_PWM_MAX_PULSE);
	zassert_equal(robotcar_motor_pwm_apply_dead_zone(ROBOTCAR_CAR_MECANUM,
							 -5000),
		      -(int16_t)ROBOTCAR_MOTOR_PWM_MAX_PULSE);
}

ZTEST_SUITE(motor_pwm, NULL, NULL, NULL, NULL, NULL);
