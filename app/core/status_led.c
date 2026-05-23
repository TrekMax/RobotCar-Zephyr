#include "robotcar/status_led.h"

#include <stddef.h>

#define ROBOTCAR_STATUS_LED_HEARTBEAT_PERIOD_TICKS 30u

void robotcar_status_led_init(struct robotcar_status_led_state *state)
{
	if (state == NULL) {
		return;
	}

	*state = (struct robotcar_status_led_state){
		.status_on = true,
		.system_on = true,
	};
}

bool robotcar_status_led_tick_100ms(struct robotcar_status_led_state *state)
{
	if (state == NULL) {
		return false;
	}

	const bool previous = state->status_on;

	state->heartbeat_count++;
	if (state->heartbeat_count > ROBOTCAR_STATUS_LED_HEARTBEAT_PERIOD_TICKS) {
		state->heartbeat_count = 0u;
	}

	switch (state->heartbeat_count) {
	case 0u:
	case 2u:
		state->status_on = true;
		break;
	case 1u:
	case 3u:
		state->status_on = false;
		break;
	default:
		break;
	}

	return previous != state->status_on;
}

bool robotcar_status_led_status_on(const struct robotcar_status_led_state *state)
{
	return (state != NULL) && state->status_on;
}

bool robotcar_status_led_system_on(const struct robotcar_status_led_state *state)
{
	return (state != NULL) && state->system_on;
}
