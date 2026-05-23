#ifndef ROBOTCAR_BUTTON_H
#define ROBOTCAR_BUTTON_H

#include <stdbool.h>
#include <stdint.h>

#define ROBOTCAR_BUTTON_DEBOUNCE_TICKS 2u
#define ROBOTCAR_BUTTON_LONG_PRESS_TICKS 1000u

enum robotcar_button_event {
	ROBOTCAR_BUTTON_EVENT_NONE = 0,
	ROBOTCAR_BUTTON_EVENT_SHORT_PRESS = 1,
	ROBOTCAR_BUTTON_EVENT_LONG_PRESS = 2,
};

struct robotcar_button_state {
	uint16_t pressed_ticks;
	bool short_reported;
	bool long_reported;
};

void robotcar_button_init(struct robotcar_button_state *state);
enum robotcar_button_event robotcar_button_update(
	struct robotcar_button_state *state, bool pressed);

#endif
