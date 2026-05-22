#include "robotcar/motion_safety.h"

#include <stddef.h>
#include <stdlib.h>

static bool high_pwm_without_encoder_delta(
	const int16_t pwm[ROBOTCAR_MOTION_MOTOR_COUNT],
	const int32_t offset[ROBOTCAR_MOTION_MOTOR_COUNT])
{
	for (size_t i = 0; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
		if ((abs((int)pwm[i]) >= ROBOTCAR_MOTION_SAFETY_STALL_PWM_THRESHOLD) &&
		    (labs(offset[i]) <= ROBOTCAR_MOTION_SAFETY_STALL_ENCODER_DELTA)) {
			return true;
		}
	}
	return false;
}

void robotcar_motion_safety_init(struct robotcar_motion_safety_state *state)
{
	if (state == NULL) {
		return;
	}

	*state = (struct robotcar_motion_safety_state){ 0 };
}

void robotcar_motion_safety_arm(struct robotcar_motion_safety_state *state)
{
	if (state == NULL) {
		return;
	}

	state->active = true;
	state->timeout_ticks = ROBOTCAR_MOTION_SAFETY_TIMEOUT_TICKS;
	state->stall_ticks = 0;
}

void robotcar_motion_safety_disarm(struct robotcar_motion_safety_state *state)
{
	if (state == NULL) {
		return;
	}

	state->active = false;
	state->timeout_ticks = 0;
	state->stall_ticks = 0;
}

bool robotcar_motion_safety_is_active(
	const struct robotcar_motion_safety_state *state)
{
	return (state != NULL) && state->active;
}

uint8_t robotcar_motion_safety_tick(
	struct robotcar_motion_safety_state *state, bool motion_active,
	const int16_t pwm[ROBOTCAR_MOTION_MOTOR_COUNT],
	const int32_t offset[ROBOTCAR_MOTION_MOTOR_COUNT])
{
	if ((state == NULL) || !state->active || !motion_active ||
	    (pwm == NULL) || (offset == NULL)) {
		if (state != NULL && !motion_active) {
			robotcar_motion_safety_disarm(state);
		}
		return ROBOTCAR_MOTION_SAFETY_NONE;
	}

	if (state->timeout_ticks > 0u) {
		state->timeout_ticks--;
	}
	if (state->timeout_ticks == 0u) {
		robotcar_motion_safety_disarm(state);
		return ROBOTCAR_MOTION_SAFETY_TIMEOUT;
	}

	if (high_pwm_without_encoder_delta(pwm, offset)) {
		state->stall_ticks++;
	} else {
		state->stall_ticks = 0;
	}

	if (state->stall_ticks >= ROBOTCAR_MOTION_SAFETY_STALL_TICKS) {
		robotcar_motion_safety_disarm(state);
		return ROBOTCAR_MOTION_SAFETY_STALL;
	}

	return ROBOTCAR_MOTION_SAFETY_NONE;
}
