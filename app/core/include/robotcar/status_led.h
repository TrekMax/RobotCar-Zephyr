#ifndef ROBOTCAR_STATUS_LED_H
#define ROBOTCAR_STATUS_LED_H

#include <stdbool.h>
#include <stdint.h>

struct robotcar_status_led_state {
	uint8_t heartbeat_count;
	bool status_on;
	bool system_on;
};

void robotcar_status_led_init(struct robotcar_status_led_state *state);
bool robotcar_status_led_tick_100ms(struct robotcar_status_led_state *state);
bool robotcar_status_led_status_on(const struct robotcar_status_led_state *state);
bool robotcar_status_led_system_on(const struct robotcar_status_led_state *state);

#endif
