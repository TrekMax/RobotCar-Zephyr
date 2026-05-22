#include "robotcar/protocol.h"

enum {
	PARSER_WAIT_HEAD = 0,
	PARSER_WAIT_DEVICE,
	PARSER_WAIT_LENGTH,
	PARSER_WAIT_BODY,
};

static void parser_reset(struct robotcar_protocol_parser *parser)
{
	parser->state = PARSER_WAIT_HEAD;
	parser->index = 0;
	parser->frame_len = 0;
}

void robotcar_protocol_parser_init(struct robotcar_protocol_parser *parser,
				   uint8_t expected_device_id)
{
	if (parser == NULL) {
		return;
	}

	parser->expected_device_id = expected_device_id;
	parser_reset(parser);
}

enum robotcar_protocol_result robotcar_protocol_parse_byte(
	struct robotcar_protocol_parser *parser, uint8_t byte,
	struct robotcar_frame *frame)
{
	if (parser == NULL || frame == NULL) {
		return ROBOTCAR_PROTOCOL_FRAME_DROPPED;
	}

	switch (parser->state) {
	case PARSER_WAIT_HEAD:
		if (byte == ROBOTCAR_PTO_HEAD) {
			parser->buffer[0] = byte;
			parser->index = 1;
			parser->state = PARSER_WAIT_DEVICE;
		}
		break;
	case PARSER_WAIT_DEVICE:
		if (byte == ROBOTCAR_PTO_HEAD) {
			parser->buffer[0] = byte;
			parser->index = 1;
			break;
		}
		if (byte != parser->expected_device_id) {
			parser_reset(parser);
			return ROBOTCAR_PROTOCOL_FRAME_DROPPED;
		}
		parser->buffer[1] = byte;
		parser->index = 2;
		parser->state = PARSER_WAIT_LENGTH;
		break;
	case PARSER_WAIT_LENGTH:
		if (byte < 3u || byte > (ROBOTCAR_PROTOCOL_MAX_PAYLOAD + 3u)) {
			parser_reset(parser);
			return ROBOTCAR_PROTOCOL_FRAME_DROPPED;
		}
		parser->frame_len = byte;
		parser->buffer[2] = byte;
		parser->index = 3;
		parser->state = PARSER_WAIT_BODY;
		break;
	case PARSER_WAIT_BODY:
		parser->buffer[parser->index++] = byte;
		if (parser->index >= (uint8_t)(parser->frame_len + 2u)) {
			const uint8_t checksum = parser->buffer[parser->index - 1u];
			const uint8_t computed =
				robotcar_protocol_checksum(&parser->buffer[2],
							   parser->frame_len - 1u);

			if (checksum != computed) {
				parser_reset(parser);
				return ROBOTCAR_PROTOCOL_FRAME_DROPPED;
			}

			frame->device_id = parser->buffer[1];
			frame->function = parser->buffer[3];
			frame->payload_len = parser->frame_len - 3u;
			for (uint8_t i = 0; i < frame->payload_len; i++) {
				frame->payload[i] = parser->buffer[4u + i];
			}
			parser_reset(parser);
			return ROBOTCAR_PROTOCOL_FRAME_READY;
		}
		break;
	default:
		parser_reset(parser);
		return ROBOTCAR_PROTOCOL_FRAME_DROPPED;
	}

	return ROBOTCAR_PROTOCOL_WAITING;
}

int robotcar_protocol_pack_serial(uint8_t device_id, uint8_t function,
				  const uint8_t *payload, uint8_t payload_len,
				  uint8_t *out, size_t out_size)
{
	const size_t total_len = (size_t)payload_len + 5u;
	const uint8_t frame_len = payload_len + 3u;

	if (out == NULL || payload_len > ROBOTCAR_PROTOCOL_MAX_PAYLOAD ||
	    out_size < total_len || (payload == NULL && payload_len > 0u)) {
		return -1;
	}

	out[0] = ROBOTCAR_PTO_HEAD;
	out[1] = device_id;
	out[2] = frame_len;
	out[3] = function;
	for (uint8_t i = 0; i < payload_len; i++) {
		out[4u + i] = payload[i];
	}
	out[total_len - 1u] = robotcar_protocol_checksum(&out[2], frame_len - 1u);

	return (int)total_len;
}

bool robotcar_protocol_parse_can(const uint8_t data[ROBOTCAR_CAN_DLC],
				 struct robotcar_frame *frame)
{
	if (data == NULL || frame == NULL || data[0] != ROBOTCAR_PTO_DEVICE_ID) {
		return false;
	}

	if (robotcar_protocol_checksum(&data[1], 6u) != data[7]) {
		return false;
	}

	frame->device_id = data[0];
	frame->function = data[1];
	frame->payload_len = ROBOTCAR_CAN_PAYLOAD_SIZE;
	for (uint8_t i = 0; i < ROBOTCAR_CAN_PAYLOAD_SIZE; i++) {
		frame->payload[i] = data[2u + i];
	}

	return true;
}

int robotcar_protocol_pack_can(uint8_t function,
			       const uint8_t payload[ROBOTCAR_CAN_PAYLOAD_SIZE],
			       uint8_t out[ROBOTCAR_CAN_DLC])
{
	if (out == NULL) {
		return -1;
	}

	out[0] = ROBOTCAR_PTO_DEVICE_ID;
	out[1] = function;
	for (uint8_t i = 0; i < ROBOTCAR_CAN_PAYLOAD_SIZE; i++) {
		out[2u + i] = payload == NULL ? 0u : payload[i];
	}
	out[7] = robotcar_protocol_checksum(&out[1], 6u);

	return ROBOTCAR_CAN_DLC;
}

uint8_t robotcar_protocol_checksum(const uint8_t *data, size_t len)
{
	uint8_t checksum = 0;

	if (data == NULL) {
		return 0;
	}

	for (size_t i = 0; i < len; i++) {
		checksum = (uint8_t)(checksum + data[i]);
	}

	return checksum;
}
