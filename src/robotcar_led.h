#ifndef ROBOTCAR_ZEPHYR_LED_H
#define ROBOTCAR_ZEPHYR_LED_H

#include <stdbool.h>

int robotcar_zephyr_led_init(void);
int robotcar_zephyr_led_set_status(bool enabled);
int robotcar_zephyr_led_set_system(bool enabled);

#endif
