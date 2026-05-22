#ifndef ROBOTCAR_MOTOR_PWM_H
#define ROBOTCAR_MOTOR_PWM_H

#include <stdint.h>

#include "robotcar/motion.h"

#define ROBOTCAR_MOTOR_PWM_MAX_PULSE 3600u
#define ROBOTCAR_MOTOR_PWM_IGNORE_PULSE 1600u
#define ROBOTCAR_MOTOR_PWM_SUNRISE_IGNORE_PULSE 2000u

struct robotcar_motor_pwm_pair {
	uint16_t forward;
	uint16_t reverse;
};

int16_t robotcar_motor_pwm_apply_dead_zone(enum robotcar_car_type car_type,
					   int16_t command);
struct robotcar_motor_pwm_pair robotcar_motor_pwm_split(int16_t command);
struct robotcar_motor_pwm_pair robotcar_motor_pwm_split_for_motor(uint8_t motor_id,
								  int16_t command);

#endif
