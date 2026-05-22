#ifndef ROBOTCAR_RGB_H
#define ROBOTCAR_RGB_H

#include <stdbool.h>
#include <stdint.h>

#include "robotcar/settings.h"

#define ROBOTCAR_RGB_COUNT 14u
#define ROBOTCAR_RGB_ALL 0xffu
#define ROBOTCAR_RGB_DEFAULT_SPEED 5u

enum robotcar_rgb_effect {
	ROBOTCAR_RGB_NO_EFFECT = 0,
	ROBOTCAR_RGB_WATERFALL,
	ROBOTCAR_RGB_MARQUEE,
	ROBOTCAR_RGB_BREATHING,
	ROBOTCAR_RGB_GRADIENT,
	ROBOTCAR_RGB_STARBRIGHT,
	ROBOTCAR_RGB_BATTERY,
	ROBOTCAR_RGB_MAX_EFFECT,
};

struct robotcar_rgb_color {
	uint8_t red;
	uint8_t green;
	uint8_t blue;
};

struct robotcar_rgb_state {
	struct robotcar_rgb_color pixel[ROBOTCAR_RGB_COUNT];
	enum robotcar_rgb_effect effect;
	uint8_t speed;
	uint8_t speed_tick;
	uint8_t breathing_color;
	uint8_t breathing_level;
	bool breathing_down;
};

void robotcar_rgb_init(struct robotcar_rgb_state *state);
int robotcar_rgb_set_color(struct robotcar_rgb_state *state, uint8_t index,
			   uint8_t red, uint8_t green, uint8_t blue);
void robotcar_rgb_clear(struct robotcar_rgb_state *state);
int robotcar_rgb_set_effect(struct robotcar_rgb_state *state, uint8_t effect,
			    uint8_t speed);
int robotcar_rgb_set_breathing_color(struct robotcar_rgb_state *state,
				     uint8_t color);
bool robotcar_rgb_tick(struct robotcar_rgb_state *state);
int robotcar_rgb_show_battery(struct robotcar_rgb_state *state,
			      enum robotcar_car_type car_type, uint8_t voltage_z10);

#endif
