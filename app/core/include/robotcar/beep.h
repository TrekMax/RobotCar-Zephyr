#ifndef ROBOTCAR_BEEP_H
#define ROBOTCAR_BEEP_H

#include <stdbool.h>
#include <stdint.h>

enum robotcar_beep_mode {
	ROBOTCAR_BEEP_OFF = 0,
	ROBOTCAR_BEEP_ON_ALWAYS = 1,
	ROBOTCAR_BEEP_ON_DELAY = 2,
};

struct robotcar_beep_state {
	enum robotcar_beep_mode mode;
	uint16_t remaining_ticks;
};

void robotcar_beep_init(struct robotcar_beep_state *state);
void robotcar_beep_set(struct robotcar_beep_state *state, uint16_t duration_ms);
bool robotcar_beep_tick_10ms(struct robotcar_beep_state *state);
bool robotcar_beep_is_on(const struct robotcar_beep_state *state);

#endif
