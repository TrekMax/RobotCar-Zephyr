#include "robotcar/rgb.h"

#include <stddef.h>

#define RGB_RED_COUNT 3u

static void set_all(struct robotcar_rgb_state *state, uint8_t red, uint8_t green,
		    uint8_t blue)
{
	for (uint8_t i = 0u; i < ROBOTCAR_RGB_COUNT; i++) {
		state->pixel[i] = (struct robotcar_rgb_color){
			.red = red,
			.green = green,
			.blue = blue,
		};
	}
}

static void set_breathing_pixels(struct robotcar_rgb_state *state)
{
	const uint8_t level = state->breathing_level;

	switch (state->breathing_color) {
	case 0:
		set_all(state, level, 0u, 0u);
		break;
	case 1:
		set_all(state, 0u, level, 0u);
		break;
	case 2:
		set_all(state, 0u, 0u, level);
		break;
	case 3:
		set_all(state, level, level, 0u);
		break;
	case 4:
		set_all(state, level, 0u, level);
		break;
	case 5:
		set_all(state, 0u, level, level);
		break;
	case 6:
		set_all(state, level, level, level);
		break;
	default:
		break;
	}
}

static void advance_breathing(struct robotcar_rgb_state *state)
{
	set_breathing_pixels(state);
	if (!state->breathing_down) {
		state->breathing_level = (uint8_t)(state->breathing_level + 2u);
		if (state->breathing_level >= 150u) {
			state->breathing_down = true;
		}
	} else if (state->breathing_level >= 2u) {
		state->breathing_level = (uint8_t)(state->breathing_level - 2u);
	} else {
		state->breathing_level = 0u;
		state->breathing_down = false;
	}
}

void robotcar_rgb_init(struct robotcar_rgb_state *state)
{
	if (state == NULL) {
		return;
	}

	*state = (struct robotcar_rgb_state){
		.effect = ROBOTCAR_RGB_NO_EFFECT,
		.speed = ROBOTCAR_RGB_DEFAULT_SPEED,
		.breathing_color = 1u,
	};
}

int robotcar_rgb_set_color(struct robotcar_rgb_state *state, uint8_t index,
			   uint8_t red, uint8_t green, uint8_t blue)
{
	if (state == NULL) {
		return -1;
	}
	if (index == ROBOTCAR_RGB_ALL) {
		set_all(state, red, green, blue);
		return 0;
	}
	if (index >= ROBOTCAR_RGB_COUNT) {
		return -1;
	}

	state->pixel[index] = (struct robotcar_rgb_color){
		.red = red,
		.green = green,
		.blue = blue,
	};
	return 0;
}

void robotcar_rgb_clear(struct robotcar_rgb_state *state)
{
	if (state == NULL) {
		return;
	}

	set_all(state, 0u, 0u, 0u);
}

int robotcar_rgb_set_effect(struct robotcar_rgb_state *state, uint8_t effect,
			    uint8_t speed)
{
	if ((state == NULL) || (effect >= ROBOTCAR_RGB_MAX_EFFECT) ||
	    (speed < 1u) || (speed > 10u)) {
		return -1;
	}

	state->effect = (enum robotcar_rgb_effect)effect;
	state->speed = speed;
	return 0;
}

int robotcar_rgb_set_breathing_color(struct robotcar_rgb_state *state,
				     uint8_t color)
{
	if ((state == NULL) || (color > 6u)) {
		return -1;
	}

	state->breathing_color = color;
	return 0;
}

bool robotcar_rgb_tick(struct robotcar_rgb_state *state)
{
	bool updated = false;

	if (state == NULL) {
		return false;
	}

	if (state->effect == ROBOTCAR_RGB_NO_EFFECT) {
		return false;
	}
	if (state->speed_tick >= state->speed) {
		if (state->effect == ROBOTCAR_RGB_BREATHING) {
			advance_breathing(state);
			updated = true;
		}
		state->speed_tick = 0u;
	}
	state->speed_tick++;

	return updated;
}

int robotcar_rgb_show_battery(struct robotcar_rgb_state *state,
			      enum robotcar_car_type car_type, uint8_t voltage_z10)
{
	if (state == NULL) {
		return -1;
	}

	robotcar_rgb_clear(state);
	if (car_type == ROBOTCAR_CAR_SUNRISE) {
		if (voltage_z10 > 85u) {
			set_all(state, 255u, 0u, 0u);
		} else if (voltage_z10 >= 70u) {
			uint8_t count = (uint8_t)((voltage_z10 - 70u) *
						  (ROBOTCAR_RGB_COUNT -
						   (RGB_RED_COUNT + 1u)) /
						  14u +
						  (RGB_RED_COUNT + 1u));
			if (count > ROBOTCAR_RGB_COUNT) {
				count = ROBOTCAR_RGB_COUNT;
			}
			for (uint8_t i = 0u; i < count; i++) {
				state->pixel[i].green =
					(uint8_t)((17u - ROBOTCAR_RGB_COUNT + count) * 10u);
			}
		} else if (voltage_z10 > 65u) {
			uint8_t count = 1u;

			if (voltage_z10 > 68u) {
				count = RGB_RED_COUNT;
			} else if (voltage_z10 > 67u) {
				count = RGB_RED_COUNT - 1u;
			}
			for (uint8_t i = 0u; i < count; i++) {
				state->pixel[i].red = 150u;
			}
		} else {
			state->pixel[0].red = 10u;
		}
		return 0;
	}

	if (voltage_z10 > 130u) {
		set_all(state, 255u, 0u, 0u);
	} else if (voltage_z10 >= 100u) {
		uint8_t count = (uint8_t)((voltage_z10 - 100u) *
					  (ROBOTCAR_RGB_COUNT -
					   (RGB_RED_COUNT + 1u)) /
					  24u +
					  (RGB_RED_COUNT + 1u));
		if (count > ROBOTCAR_RGB_COUNT) {
			count = ROBOTCAR_RGB_COUNT;
		}
		for (uint8_t i = 0u; i < count; i++) {
			state->pixel[i].green =
				(uint8_t)((17u - ROBOTCAR_RGB_COUNT + count) * 10u);
		}
	} else if (voltage_z10 > 95u) {
		uint8_t count = 1u;

		if (voltage_z10 > 98u) {
			count = RGB_RED_COUNT;
		} else if (voltage_z10 > 97u) {
			count = RGB_RED_COUNT - 1u;
		}
		for (uint8_t i = 0u; i < count; i++) {
			state->pixel[i].red = 150u;
		}
	} else {
		state->pixel[0].red = 10u;
	}

	return 0;
}
