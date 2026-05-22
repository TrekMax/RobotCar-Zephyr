#ifndef ROBOTCAR_MOTION_SAFETY_H
#define ROBOTCAR_MOTION_SAFETY_H

#include <stdbool.h>
#include <stdint.h>

#include "robotcar/motion.h"

#define ROBOTCAR_MOTION_SAFETY_TIMEOUT_TICKS 50u
#define ROBOTCAR_MOTION_SAFETY_STALL_TICKS 30u
#define ROBOTCAR_MOTION_SAFETY_STALL_PWM_THRESHOLD 3000
#define ROBOTCAR_MOTION_SAFETY_STALL_ENCODER_DELTA 1

enum robotcar_motion_safety_event {
	ROBOTCAR_MOTION_SAFETY_NONE = 0u,
	ROBOTCAR_MOTION_SAFETY_TIMEOUT = 1u << 0,
	ROBOTCAR_MOTION_SAFETY_STALL = 1u << 1,
};

struct robotcar_motion_safety_state {
	bool active;
	uint16_t timeout_ticks;
	uint16_t stall_ticks;
};

void robotcar_motion_safety_init(struct robotcar_motion_safety_state *state);
void robotcar_motion_safety_arm(struct robotcar_motion_safety_state *state);
void robotcar_motion_safety_disarm(struct robotcar_motion_safety_state *state);
bool robotcar_motion_safety_is_active(
	const struct robotcar_motion_safety_state *state);
uint8_t robotcar_motion_safety_tick(
	struct robotcar_motion_safety_state *state, bool motion_active,
	const int16_t pwm[ROBOTCAR_MOTION_MOTOR_COUNT],
	const int32_t offset[ROBOTCAR_MOTION_MOTOR_COUNT]);

#endif
