#include "robotcar/beep.h"

#include <stddef.h>

void robotcar_beep_init(struct robotcar_beep_state *state)
{
	if (state == NULL) {
		return;
	}

	*state = (struct robotcar_beep_state){ 0 };
}

void robotcar_beep_set(struct robotcar_beep_state *state, uint16_t duration_ms)
{
	if (state == NULL) {
		return;
	}

	if (duration_ms == 0u) {
		state->mode = ROBOTCAR_BEEP_OFF;
		state->remaining_ticks = 0u;
		return;
	}
	if (duration_ms == 1u) {
		state->mode = ROBOTCAR_BEEP_ON_ALWAYS;
		state->remaining_ticks = 0u;
		return;
	}
	if (duration_ms >= 10u) {
		state->mode = ROBOTCAR_BEEP_ON_DELAY;
		state->remaining_ticks = duration_ms / 10u;
	}
}

bool robotcar_beep_tick_10ms(struct robotcar_beep_state *state)
{
	if ((state == NULL) || (state->mode != ROBOTCAR_BEEP_ON_DELAY)) {
		return false;
	}
	if (state->remaining_ticks > 0u) {
		state->remaining_ticks--;
	}
	if (state->remaining_ticks == 0u) {
		state->mode = ROBOTCAR_BEEP_OFF;
		return true;
	}
	return false;
}

bool robotcar_beep_is_on(const struct robotcar_beep_state *state)
{
	return (state != NULL) && (state->mode != ROBOTCAR_BEEP_OFF);
}
