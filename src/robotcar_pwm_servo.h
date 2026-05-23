#ifndef ROBOTCAR_ZEPHYR_PWM_SERVO_H
#define ROBOTCAR_ZEPHYR_PWM_SERVO_H

#include <stdint.h>

#include "robotcar/pwm_servo.h"

int robotcar_zephyr_pwm_servo_init(void);
int robotcar_zephyr_pwm_servo_set_angle(uint8_t index, uint8_t angle);
int robotcar_zephyr_pwm_servo_set_all(const uint8_t angles[ROBOTCAR_PWM_SERVO_COUNT]);

#endif
