#ifndef ROBOTCAR_ZEPHYR_MOTOR_PWM_H
#define ROBOTCAR_ZEPHYR_MOTOR_PWM_H

#include <stdint.h>

int robotcar_zephyr_motor_pwm_init(void);
int robotcar_zephyr_motor_pwm_set(const int16_t pwm[4]);

#endif
