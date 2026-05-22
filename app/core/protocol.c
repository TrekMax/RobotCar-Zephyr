#include "robotcar/protocol.h"

void robotcar_protocol_parser_init(struct robotcar_protocol_parser *parser,
				   uint8_t expected_device_id)
{
	(void)parser;
	(void)expected_device_id;
}

enum robotcar_protocol_result robotcar_protocol_parse_byte(
	struct robotcar_protocol_parser *parser, uint8_t byte,
	struct robotcar_frame *frame)
{
	(void)parser;
	(void)byte;
	(void)frame;
	return ROBOTCAR_PROTOCOL_WAITING;
}

int robotcar_protocol_pack_serial(uint8_t device_id, uint8_t function,
				  const uint8_t *payload, uint8_t payload_len,
				  uint8_t *out, size_t out_size)
{
	(void)device_id;
	(void)function;
	(void)payload;
	(void)payload_len;
	(void)out;
	(void)out_size;
	return -1;
}

bool robotcar_protocol_parse_can(const uint8_t data[ROBOTCAR_CAN_DLC],
				 struct robotcar_frame *frame)
{
	(void)data;
	(void)frame;
	return false;
}

int robotcar_protocol_pack_can(uint8_t function,
			       const uint8_t payload[ROBOTCAR_CAN_PAYLOAD_SIZE],
			       uint8_t out[ROBOTCAR_CAN_DLC])
{
	(void)function;
	(void)payload;
	(void)out;
	return -1;
}

uint8_t robotcar_protocol_checksum(const uint8_t *data, size_t len)
{
	(void)data;
	(void)len;
	return 0;
}
