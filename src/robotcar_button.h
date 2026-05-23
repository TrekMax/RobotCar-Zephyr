#ifndef ROBOTCAR_ZEPHYR_BUTTON_H
#define ROBOTCAR_ZEPHYR_BUTTON_H

#include <stdbool.h>

int robotcar_zephyr_button_init(void);
bool robotcar_zephyr_button_is_pressed(void);

#endif
