#include "robotcar/motor_pwm.h"

static uint16_t dead_zone_for_car(enum robotcar_car_type car_type)
{
	return (car_type == ROBOTCAR_CAR_SUNRISE) ?
		       ROBOTCAR_MOTOR_PWM_SUNRISE_IGNORE_PULSE :
		       ROBOTCAR_MOTOR_PWM_IGNORE_PULSE;
}

int16_t robotcar_motor_pwm_apply_dead_zone(enum robotcar_car_type car_type,
					   int16_t command)
{
	if (command == 0) {
		return 0;
	}

	int32_t magnitude = command < 0 ? -(int32_t)command : (int32_t)command;

	magnitude += dead_zone_for_car(car_type);
	if (magnitude > (int32_t)ROBOTCAR_MOTOR_PWM_MAX_PULSE) {
		magnitude = ROBOTCAR_MOTOR_PWM_MAX_PULSE;
	}

	return command < 0 ? (int16_t)-magnitude : (int16_t)magnitude;
}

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
