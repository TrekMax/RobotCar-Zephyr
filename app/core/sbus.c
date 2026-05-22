#include "robotcar/sbus.h"

void robotcar_sbus_parser_init(struct robotcar_sbus_parser *parser)
{
	(void)parser;
}

enum robotcar_sbus_result robotcar_sbus_parse_byte(
	struct robotcar_sbus_parser *parser, uint8_t byte,
	struct robotcar_sbus_frame *frame)
{
	(void)parser;
	(void)byte;
	(void)frame;
	return ROBOTCAR_SBUS_WAITING;
}

bool robotcar_sbus_parse_frame(const uint8_t raw[ROBOTCAR_SBUS_FRAME_SIZE],
			       struct robotcar_sbus_frame *frame)
{
	(void)raw;
	(void)frame;
	return false;
}

int robotcar_sbus_to_motion(enum robotcar_car_type car_type,
			    const struct robotcar_sbus_frame *frame,
			    struct robotcar_motion_command *command)
{
	(void)car_type;
	(void)frame;
	(void)command;
	return -1;
}
