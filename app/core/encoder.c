#include "robotcar/encoder.h"

#include <stddef.h>

void robotcar_encoder_state_init(struct robotcar_encoder_state *state)
{
	if (state == NULL) {
		return;
	}

	*state = (struct robotcar_encoder_state){ 0 };
}

int32_t robotcar_encoder_delta(uint32_t current, uint32_t previous,
			       uint32_t modulus)
{
	if (modulus == 0u) {
		return 0;
	}

	int64_t delta = (int64_t)current - (int64_t)previous;
	const int64_t half = (int64_t)modulus / 2;

	if (delta > half) {
		delta -= (int64_t)modulus;
	} else if (delta < -half) {
		delta += (int64_t)modulus;
	}

	return (int32_t)delta;
}

static int8_t direction_for(enum robotcar_car_type car_type, size_t motor)
{
	static const int8_t sunrise[ROBOTCAR_MOTION_MOTOR_COUNT] = { 1, -1, -1, 1 };
	static const int8_t normal[ROBOTCAR_MOTION_MOTOR_COUNT] = { -1, 1, 1, -1 };

	const int8_t *table = ((car_type == ROBOTCAR_CAR_SUNRISE) ||
			       (car_type == ROBOTCAR_CAR_MECANUM_MAX)) ?
				      sunrise :
				      normal;

	return table[motor];
}

int robotcar_encoder_update(struct robotcar_encoder_state *state,
			    enum robotcar_car_type car_type,
			    const uint32_t raw[ROBOTCAR_MOTION_MOTOR_COUNT],
			    const uint32_t modulus[ROBOTCAR_MOTION_MOTOR_COUNT])
{
	if ((state == NULL) || (raw == NULL) || (modulus == NULL)) {
		return -1;
	}

	for (size_t i = 0u; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
		if (modulus[i] == 0u) {
			return -1;
		}
	}

	if (!state->primed) {
		for (size_t i = 0u; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
			state->last_raw[i] = raw[i];
			state->offset[i] = 0;
		}
		state->primed = true;
		return 0;
	}

	for (size_t i = 0u; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
		const int32_t raw_delta =
			robotcar_encoder_delta(raw[i], state->last_raw[i],
					       modulus[i]);
		const int32_t logical_delta =
			raw_delta * (int32_t)direction_for(car_type, i);

		state->last_raw[i] = raw[i];
		state->offset[i] = logical_delta;
		state->total[i] += logical_delta;
	}

	return 0;
}
