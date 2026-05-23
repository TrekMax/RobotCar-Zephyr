#ifndef ROBOTCAR_SETTINGS_STORAGE_H
#define ROBOTCAR_SETTINGS_STORAGE_H

#include "robotcar/settings.h"

int robotcar_zephyr_settings_load(struct robotcar_settings *settings);
int robotcar_zephyr_settings_save(const struct robotcar_settings *settings);
int robotcar_zephyr_settings_reset(void);

#endif
