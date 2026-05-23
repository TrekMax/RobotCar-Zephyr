#include "robotcar/oled.h"

#include <stddef.h>

#define OLED_IMU_REFRESH_TICKS 5u
#define OLED_VOLTAGE_REFRESH_TICKS 100u
#define OLED_DEFAULT_REFRESH_TICKS 10u

void robotcar_oled_init(struct robotcar_oled_state *state)
{
	if (state == NULL) {
		return;
	}

	*state = (struct robotcar_oled_state){
		.flag = ROBOTCAR_OLED_FLAG_MAX,
	};
}

int robotcar_oled_set_flag(struct robotcar_oled_state *state, uint8_t flag)
{
	if (state == NULL) {
		return -1;
	}

	state->refresh_ticks = 0u;
	if (flag >= ROBOTCAR_OLED_FLAG_MAX) {
		state->flag = ROBOTCAR_OLED_FLAG_NO_DISPLAY;
		return -1;
	}

	state->flag = flag;
	return 0;
}

static uint8_t refresh_threshold(uint8_t flag)
{
	switch (flag) {
	case ROBOTCAR_OLED_FLAG_IMU:
		return OLED_IMU_REFRESH_TICKS;
	case ROBOTCAR_OLED_FLAG_VOLTAGE:
		return OLED_VOLTAGE_REFRESH_TICKS;
	case ROBOTCAR_OLED_FLAG_MOTOR_SPEED:
	case ROBOTCAR_OLED_FLAG_UART_SERVO:
		return OLED_DEFAULT_REFRESH_TICKS;
	default:
		return 0u;
	}
}

enum robotcar_oled_event robotcar_oled_tick_10ms(struct robotcar_oled_state *state)
{
	uint8_t threshold;

	if (state == NULL) {
		return ROBOTCAR_OLED_EVENT_NONE;
	}
	if (state->flag == ROBOTCAR_OLED_FLAG_MAX) {
		return ROBOTCAR_OLED_EVENT_NONE;
	}
	if (state->flag == ROBOTCAR_OLED_FLAG_NO_DISPLAY) {
		state->flag = ROBOTCAR_OLED_FLAG_MAX;
		state->refresh_ticks = 0u;
		return ROBOTCAR_OLED_EVENT_CLEAR;
	}

	threshold = refresh_threshold(state->flag);
	if (threshold == 0u) {
		state->flag = ROBOTCAR_OLED_FLAG_NO_DISPLAY;
		return ROBOTCAR_OLED_EVENT_CLEAR;
	}

	state->refresh_ticks++;
	if (state->refresh_ticks >= threshold) {
		state->refresh_ticks = 0u;
		return ROBOTCAR_OLED_EVENT_REFRESH;
	}

	return ROBOTCAR_OLED_EVENT_NONE;
}
