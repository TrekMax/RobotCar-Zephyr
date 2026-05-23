#ifndef ROBOTCAR_RGB_STRIP_H
#define ROBOTCAR_RGB_STRIP_H

#include "robotcar/rgb.h"

int robotcar_rgb_strip_init(void);
int robotcar_rgb_strip_update(const struct robotcar_rgb_state *state);

#endif
