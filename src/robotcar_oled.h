#ifndef ROBOTCAR_ZEPHYR_OLED_H
#define ROBOTCAR_ZEPHYR_OLED_H

#include <stdint.h>

#include "robotcar/report_service.h"

int robotcar_zephyr_oled_init(void);
int robotcar_zephyr_oled_clear(void);
int robotcar_zephyr_oled_show_boot(uint8_t car_type, uint8_t major,
				   uint8_t minor);
int robotcar_zephyr_oled_show_page(
	uint8_t flag, const struct robotcar_report_snapshot *snapshot,
	const int16_t motor_pwm[4], uint8_t test_mode);

#endif
