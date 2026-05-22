#include <zephyr/ztest.h>

#include "robotcar/motion_safety.h"

ZTEST(motion_safety, test_motion_timeout_expires_without_refresh)
{
	struct robotcar_motion_safety_state state;
	int16_t pwm[4] = { 0 };
	int32_t offset[4] = { 0 };
	uint8_t event = ROBOTCAR_MOTION_SAFETY_NONE;

	robotcar_motion_safety_init(&state);
	robotcar_motion_safety_arm(&state);

	for (uint16_t i = 0; i < ROBOTCAR_MOTION_SAFETY_TIMEOUT_TICKS; i++) {
		event = robotcar_motion_safety_tick(&state, true, pwm, offset);
	}

	zassert_equal(event, ROBOTCAR_MOTION_SAFETY_TIMEOUT);
	zassert_false(robotcar_motion_safety_is_active(&state));
}

ZTEST(motion_safety, test_motion_refresh_prevents_timeout)
{
	struct robotcar_motion_safety_state state;
	int16_t pwm[4] = { 0 };
	int32_t offset[4] = { 0 };

	robotcar_motion_safety_init(&state);
	robotcar_motion_safety_arm(&state);

	for (uint16_t i = 0; i < ROBOTCAR_MOTION_SAFETY_TIMEOUT_TICKS - 1u; i++) {
		zassert_equal(robotcar_motion_safety_tick(&state, true, pwm, offset),
			      ROBOTCAR_MOTION_SAFETY_NONE);
	}

	robotcar_motion_safety_arm(&state);
	zassert_equal(robotcar_motion_safety_tick(&state, true, pwm, offset),
		      ROBOTCAR_MOTION_SAFETY_NONE);
}

ZTEST(motion_safety, test_stall_requires_high_pwm_and_low_encoder_delta)
{
	struct robotcar_motion_safety_state state;
	int16_t pwm[4] = { ROBOTCAR_MOTION_SAFETY_STALL_PWM_THRESHOLD, 0, 0, 0 };
	int32_t offset[4] = { 0 };
	uint8_t event = ROBOTCAR_MOTION_SAFETY_NONE;

	robotcar_motion_safety_init(&state);
	robotcar_motion_safety_arm(&state);

	for (uint16_t i = 0; i < ROBOTCAR_MOTION_SAFETY_STALL_TICKS; i++) {
		event = robotcar_motion_safety_tick(&state, true, pwm, offset);
	}

	zassert_equal(event, ROBOTCAR_MOTION_SAFETY_STALL);
	zassert_false(robotcar_motion_safety_is_active(&state));
}

ZTEST(motion_safety, test_encoder_movement_resets_stall_counter)
{
	struct robotcar_motion_safety_state state;
	int16_t pwm[4] = { ROBOTCAR_MOTION_SAFETY_STALL_PWM_THRESHOLD, 0, 0, 0 };
	int32_t offset[4] = { 0 };

	robotcar_motion_safety_init(&state);
	robotcar_motion_safety_arm(&state);

	for (uint16_t i = 0; i < ROBOTCAR_MOTION_SAFETY_STALL_TICKS - 1u; i++) {
		zassert_equal(robotcar_motion_safety_tick(&state, true, pwm, offset),
			      ROBOTCAR_MOTION_SAFETY_NONE);
	}
	offset[0] = ROBOTCAR_MOTION_SAFETY_STALL_ENCODER_DELTA + 1;
	zassert_equal(robotcar_motion_safety_tick(&state, true, pwm, offset),
		      ROBOTCAR_MOTION_SAFETY_NONE);
	offset[0] = 0;
	zassert_equal(robotcar_motion_safety_tick(&state, true, pwm, offset),
		      ROBOTCAR_MOTION_SAFETY_NONE);
}

ZTEST(motion_safety, test_low_pwm_does_not_count_as_stall)
{
	struct robotcar_motion_safety_state state;
	int16_t pwm[4] = { ROBOTCAR_MOTION_SAFETY_STALL_PWM_THRESHOLD - 1, 0, 0, 0 };
	int32_t offset[4] = { 0 };

	robotcar_motion_safety_init(&state);
	robotcar_motion_safety_arm(&state);

	for (uint16_t i = 0; i < ROBOTCAR_MOTION_SAFETY_STALL_TICKS + 1u; i++) {
		zassert_equal(robotcar_motion_safety_tick(&state, true, pwm, offset),
			      ROBOTCAR_MOTION_SAFETY_NONE);
	}
}

ZTEST_SUITE(motion_safety, NULL, NULL, NULL, NULL, NULL);
