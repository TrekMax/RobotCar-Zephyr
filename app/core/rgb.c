#include "robotcar/rgb.h"

void robotcar_rgb_init(struct robotcar_rgb_state *state)
{
	(void)state;
}

int robotcar_rgb_set_color(struct robotcar_rgb_state *state, uint8_t index,
			   uint8_t red, uint8_t green, uint8_t blue)
{
	(void)state;
	(void)index;
	(void)red;
	(void)green;
	(void)blue;
	return -1;
}

void robotcar_rgb_clear(struct robotcar_rgb_state *state)
{
	(void)state;
}

int robotcar_rgb_set_effect(struct robotcar_rgb_state *state, uint8_t effect,
			    uint8_t speed)
{
	(void)state;
	(void)effect;
	(void)speed;
	return -1;
}

int robotcar_rgb_set_breathing_color(struct robotcar_rgb_state *state,
				     uint8_t color)
{
	(void)state;
	(void)color;
	return -1;
}

bool robotcar_rgb_tick(struct robotcar_rgb_state *state)
{
	(void)state;
	return false;
}

int robotcar_rgb_show_battery(struct robotcar_rgb_state *state,
			      enum robotcar_car_type car_type, uint8_t voltage_z10)
{
	(void)state;
	(void)car_type;
	(void)voltage_z10;
	return -1;
}
