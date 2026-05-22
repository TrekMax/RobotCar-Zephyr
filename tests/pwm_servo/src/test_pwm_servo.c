#include <zephyr/ztest.h>

#include "robotcar/pwm_servo.h"

ZTEST(pwm_servo, test_init_sets_legacy_default_angle_and_ticks)
{
	struct robotcar_pwm_servo_state state;

	robotcar_pwm_servo_init(&state);

	for (size_t i = 0; i < ROBOTCAR_PWM_SERVO_COUNT; i++) {
		zassert_equal(state.angle[i], ROBOTCAR_PWM_SERVO_DEFAULT_ANGLE);
		zassert_equal(state.pulse_ticks[i], 149);
	}
}

ZTEST(pwm_servo, test_angle_conversion_matches_legacy_formula)
{
	zassert_equal(robotcar_pwm_servo_angle_to_ticks(0), 50);
	zassert_equal(robotcar_pwm_servo_angle_to_ticks(90), 149);
	zassert_equal(robotcar_pwm_servo_angle_to_ticks(180), 248);
}

ZTEST(pwm_servo, test_set_angle_updates_one_channel)
{
	struct robotcar_pwm_servo_state state;

	robotcar_pwm_servo_init(&state);

	zassert_equal(robotcar_pwm_servo_set_angle(&state, 2, 45), 0);
	zassert_equal(state.angle[2], 45);
	zassert_equal(state.pulse_ticks[2], 99);
	zassert_equal(state.angle[1], ROBOTCAR_PWM_SERVO_DEFAULT_ANGLE);
}

ZTEST(pwm_servo, test_set_angle_rejects_invalid_channel_and_angle)
{
	struct robotcar_pwm_servo_state state;

	robotcar_pwm_servo_init(&state);

	zassert_equal(robotcar_pwm_servo_set_angle(&state, ROBOTCAR_PWM_SERVO_COUNT, 45),
		      -1);
	zassert_equal(robotcar_pwm_servo_set_angle(&state, 1, 181), -1);
	zassert_equal(state.angle[1], ROBOTCAR_PWM_SERVO_DEFAULT_ANGLE);
	zassert_equal(state.pulse_ticks[1], 149);
}

ZTEST(pwm_servo, test_set_all_updates_valid_channels_and_reports_invalid_input)
{
	struct robotcar_pwm_servo_state state;
	const uint8_t angles[ROBOTCAR_PWM_SERVO_COUNT] = { 0, 181, 45, 180 };

	robotcar_pwm_servo_init(&state);

	zassert_equal(robotcar_pwm_servo_set_all(&state, angles), -1);
	zassert_equal(state.angle[0], 0);
	zassert_equal(state.pulse_ticks[0], 50);
	zassert_equal(state.angle[1], ROBOTCAR_PWM_SERVO_DEFAULT_ANGLE);
	zassert_equal(state.pulse_ticks[1], 149);
	zassert_equal(state.angle[2], 45);
	zassert_equal(state.pulse_ticks[2], 99);
	zassert_equal(state.angle[3], 180);
	zassert_equal(state.pulse_ticks[3], 248);
}

ZTEST(pwm_servo, test_null_state_is_rejected)
{
	const uint8_t angles[ROBOTCAR_PWM_SERVO_COUNT] = { 0, 45, 90, 180 };

	robotcar_pwm_servo_init(NULL);
	zassert_equal(robotcar_pwm_servo_set_angle(NULL, 0, 90), -1);
	zassert_equal(robotcar_pwm_servo_set_all(NULL, angles), -1);
	zassert_equal(robotcar_pwm_servo_set_all(&(struct robotcar_pwm_servo_state){ 0 },
						 NULL),
		      -1);
}

ZTEST_SUITE(pwm_servo, NULL, NULL, NULL, NULL, NULL);
