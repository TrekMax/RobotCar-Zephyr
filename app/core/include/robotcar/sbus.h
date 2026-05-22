#ifndef ROBOTCAR_SBUS_H
#define ROBOTCAR_SBUS_H

#include <stdbool.h>
#include <stdint.h>

#include "robotcar/motion.h"

#define ROBOTCAR_SBUS_FRAME_SIZE 25u
#define ROBOTCAR_SBUS_CHANNEL_COUNT 18u
#define ROBOTCAR_SBUS_START 0x0fu
#define ROBOTCAR_SBUS_END 0x00u
#define ROBOTCAR_SBUS_MIDDLE_VALUE 1000
#define ROBOTCAR_SBUS_DEADBAND 60

enum robotcar_sbus_signal {
	ROBOTCAR_SBUS_SIGNAL_OK = 0x00,
	ROBOTCAR_SBUS_SIGNAL_LOST = 0x01,
	ROBOTCAR_SBUS_SIGNAL_FAILSAFE = 0x03,
};

enum robotcar_sbus_result {
	ROBOTCAR_SBUS_WAITING = 0,
	ROBOTCAR_SBUS_FRAME_READY,
	ROBOTCAR_SBUS_FRAME_DROPPED,
};

struct robotcar_sbus_frame {
	int16_t channels[ROBOTCAR_SBUS_CHANNEL_COUNT];
	enum robotcar_sbus_signal signal;
	bool digital_ch17;
	bool digital_ch18;
};

struct robotcar_sbus_parser {
	uint8_t index;
	bool started;
	uint8_t buffer[ROBOTCAR_SBUS_FRAME_SIZE];
};

void robotcar_sbus_parser_init(struct robotcar_sbus_parser *parser);
enum robotcar_sbus_result robotcar_sbus_parse_byte(
	struct robotcar_sbus_parser *parser, uint8_t byte,
	struct robotcar_sbus_frame *frame);
bool robotcar_sbus_parse_frame(const uint8_t raw[ROBOTCAR_SBUS_FRAME_SIZE],
			       struct robotcar_sbus_frame *frame);
int robotcar_sbus_to_motion(enum robotcar_car_type car_type,
			    const struct robotcar_sbus_frame *frame,
			    struct robotcar_motion_command *command);

#endif
