#ifndef ROBOTCAR_PWM_SERVO_H
#define ROBOTCAR_PWM_SERVO_H

#include <stdint.h>

#define ROBOTCAR_PWM_SERVO_COUNT 4u
#define ROBOTCAR_PWM_SERVO_DEFAULT_ANGLE 90u
#define ROBOTCAR_PWM_SERVO_MAX_ANGLE 180u
#define ROBOTCAR_PWM_SERVO_PERIOD_TICKS 2000u

struct robotcar_pwm_servo_state {
	uint8_t angle[ROBOTCAR_PWM_SERVO_COUNT];
	uint16_t pulse_ticks[ROBOTCAR_PWM_SERVO_COUNT];
};

void robotcar_pwm_servo_init(struct robotcar_pwm_servo_state *state);
uint16_t robotcar_pwm_servo_angle_to_ticks(uint8_t angle);
int robotcar_pwm_servo_set_angle(struct robotcar_pwm_servo_state *state,
				 uint8_t index, uint8_t angle);
int robotcar_pwm_servo_set_all(struct robotcar_pwm_servo_state *state,
			       const uint8_t angles[ROBOTCAR_PWM_SERVO_COUNT]);

#endif
