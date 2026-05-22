#include "robotcar/pwm_servo.h"

#include <stddef.h>

void robotcar_pwm_servo_init(struct robotcar_pwm_servo_state *state)
{
	if (state == NULL) {
		return;
	}

	for (uint8_t i = 0u; i < ROBOTCAR_PWM_SERVO_COUNT; i++) {
		state->angle[i] = ROBOTCAR_PWM_SERVO_DEFAULT_ANGLE;
		state->pulse_ticks[i] =
			robotcar_pwm_servo_angle_to_ticks(ROBOTCAR_PWM_SERVO_DEFAULT_ANGLE);
	}
}

uint16_t robotcar_pwm_servo_angle_to_ticks(uint8_t angle)
{
	return (uint16_t)(((uint16_t)angle * 11u + 500u) / 10u);
}

int robotcar_pwm_servo_set_angle(struct robotcar_pwm_servo_state *state,
				 uint8_t index, uint8_t angle)
{
	if ((state == NULL) || (index >= ROBOTCAR_PWM_SERVO_COUNT) ||
	    (angle > ROBOTCAR_PWM_SERVO_MAX_ANGLE)) {
		return -1;
	}

	state->angle[index] = angle;
	state->pulse_ticks[index] = robotcar_pwm_servo_angle_to_ticks(angle);
	return 0;
}

int robotcar_pwm_servo_set_all(struct robotcar_pwm_servo_state *state,
			       const uint8_t angles[ROBOTCAR_PWM_SERVO_COUNT])
{
	int status = 0;

	if ((state == NULL) || (angles == NULL)) {
		return -1;
	}

	for (uint8_t i = 0u; i < ROBOTCAR_PWM_SERVO_COUNT; i++) {
		if (robotcar_pwm_servo_set_angle(state, i, angles[i]) != 0) {
			status = -1;
		}
	}

	return status;
}
