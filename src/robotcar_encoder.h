#ifndef ROBOTCAR_ZEPHYR_ENCODER_H
#define ROBOTCAR_ZEPHYR_ENCODER_H

#include "robotcar/encoder.h"
#include "robotcar/motion.h"

int robotcar_zephyr_encoder_init(void);
int robotcar_zephyr_encoder_sample(enum robotcar_car_type car_type,
				   struct robotcar_encoder_state *state);

#endif
