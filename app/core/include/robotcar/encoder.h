#ifndef ROBOTCAR_ENCODER_H
#define ROBOTCAR_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#include "robotcar/motion.h"

struct robotcar_encoder_state {
	bool primed;
	uint32_t last_raw[ROBOTCAR_MOTION_MOTOR_COUNT];
	int32_t offset[ROBOTCAR_MOTION_MOTOR_COUNT];
	int32_t total[ROBOTCAR_MOTION_MOTOR_COUNT];
};

void robotcar_encoder_state_init(struct robotcar_encoder_state *state);
int32_t robotcar_encoder_delta(uint32_t current, uint32_t previous,
			       uint32_t modulus);
int robotcar_encoder_update(struct robotcar_encoder_state *state,
			    enum robotcar_car_type car_type,
			    const uint32_t raw[ROBOTCAR_MOTION_MOTOR_COUNT],
			    const uint32_t modulus[ROBOTCAR_MOTION_MOTOR_COUNT]);

#endif
