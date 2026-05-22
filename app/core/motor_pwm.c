#include "robotcar/motor_pwm.h"

struct robotcar_motor_pwm_pair robotcar_motor_pwm_split(int16_t command)
{
	struct robotcar_motor_pwm_pair pair = { 0 };

	if (command >= 0) {
		pair.forward = (uint16_t)command;
		if (pair.forward > ROBOTCAR_MOTOR_PWM_MAX_PULSE) {
			pair.forward = ROBOTCAR_MOTOR_PWM_MAX_PULSE;
		}
		return pair;
	}

	const int32_t reverse = -(int32_t)command;

	pair.reverse = reverse > ROBOTCAR_MOTOR_PWM_MAX_PULSE ?
			       ROBOTCAR_MOTOR_PWM_MAX_PULSE :
			       (uint16_t)reverse;
	return pair;
}

struct robotcar_motor_pwm_pair robotcar_motor_pwm_split_for_motor(uint8_t motor_id,
								  int16_t command)
{
	if (motor_id < 2u) {
		command = (int16_t)-command;
	}

	return robotcar_motor_pwm_split(command);
}
