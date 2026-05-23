#ifndef ROBOTCAR_ZEPHYR_BEEP_H
#define ROBOTCAR_ZEPHYR_BEEP_H

#include <stdbool.h>

int robotcar_zephyr_beep_init(void);
int robotcar_zephyr_beep_set(bool enabled);

#endif
