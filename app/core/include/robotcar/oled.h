#ifndef ROBOTCAR_OLED_H
#define ROBOTCAR_OLED_H

#include <stdint.h>

enum robotcar_oled_flag {
	ROBOTCAR_OLED_FLAG_NO_DISPLAY = 0,
	ROBOTCAR_OLED_FLAG_IMU = 1,
	ROBOTCAR_OLED_FLAG_VOLTAGE = 2,
	ROBOTCAR_OLED_FLAG_MOTOR_SPEED = 3,
	ROBOTCAR_OLED_FLAG_UART_SERVO = 4,
	ROBOTCAR_OLED_FLAG_MAX = 5,
};

enum robotcar_oled_event {
	ROBOTCAR_OLED_EVENT_NONE = 0,
	ROBOTCAR_OLED_EVENT_CLEAR,
	ROBOTCAR_OLED_EVENT_REFRESH,
};

struct robotcar_oled_state {
	uint8_t flag;
	uint8_t refresh_ticks;
};

void robotcar_oled_init(struct robotcar_oled_state *state);
int robotcar_oled_set_flag(struct robotcar_oled_state *state, uint8_t flag);
enum robotcar_oled_event robotcar_oled_tick_10ms(struct robotcar_oled_state *state);

#endif
