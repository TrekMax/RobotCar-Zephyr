#ifndef ROBOTCAR_MOTOR_PWM_H
#define ROBOTCAR_MOTOR_PWM_H

#include <stdint.h>

#define ROBOTCAR_MOTOR_PWM_MAX_PULSE 3600u

struct robotcar_motor_pwm_pair {
	uint16_t forward;
	uint16_t reverse;
};

struct robotcar_motor_pwm_pair robotcar_motor_pwm_split(int16_t command);
struct robotcar_motor_pwm_pair robotcar_motor_pwm_split_for_motor(uint8_t motor_id,
								  int16_t command);

#endif
