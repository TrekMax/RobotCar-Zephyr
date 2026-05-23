#include "robotcar/button.h"

#include <stddef.h>

void robotcar_button_init(struct robotcar_button_state *state)
{
	if (state == NULL) {
		return;
	}

	*state = (struct robotcar_button_state){ 0 };
}

enum robotcar_button_event robotcar_button_update(
	struct robotcar_button_state *state, bool pressed)
{
	if (state == NULL) {
		return ROBOTCAR_BUTTON_EVENT_NONE;
	}
	if (!pressed) {
		*state = (struct robotcar_button_state){ 0 };
		return ROBOTCAR_BUTTON_EVENT_NONE;
	}

	if (state->pressed_ticks < UINT16_MAX) {
		state->pressed_ticks++;
	}

	if (!state->short_reported &&
	    (state->pressed_ticks >= ROBOTCAR_BUTTON_DEBOUNCE_TICKS)) {
		state->short_reported = true;
		return ROBOTCAR_BUTTON_EVENT_SHORT_PRESS;
	}

	if (!state->long_reported &&
	    (state->pressed_ticks >= ROBOTCAR_BUTTON_LONG_PRESS_TICKS)) {
		state->long_reported = true;
		return ROBOTCAR_BUTTON_EVENT_LONG_PRESS;
	}

	return ROBOTCAR_BUTTON_EVENT_NONE;
}
