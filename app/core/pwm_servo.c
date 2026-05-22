#include "robotcar/pwm_servo.h"

void robotcar_pwm_servo_init(struct robotcar_pwm_servo_state *state)
{
	(void)state;
}

uint16_t robotcar_pwm_servo_angle_to_ticks(uint8_t angle)
{
	(void)angle;
	return 0u;
}

int robotcar_pwm_servo_set_angle(struct robotcar_pwm_servo_state *state,
				 uint8_t index, uint8_t angle)
{
	(void)state;
	(void)index;
	(void)angle;
	return -1;
}

int robotcar_pwm_servo_set_all(struct robotcar_pwm_servo_state *state,
			       const uint8_t angles[ROBOTCAR_PWM_SERVO_COUNT])
{
	(void)state;
	(void)angles;
	return -1;
}
