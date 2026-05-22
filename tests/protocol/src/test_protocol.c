#include <zephyr/ztest.h>

#include "robotcar/protocol.h"

ZTEST(protocol, test_checksum_accumulates_low_byte)
{
	const uint8_t data[] = {0x05, ROBOTCAR_FUNC_BEEP, 0x34, 0x12};

	zassert_equal(robotcar_protocol_checksum(data, sizeof(data)), 0x4d);
}

ZTEST(protocol, test_parse_valid_serial_frame)
{
	struct robotcar_protocol_parser parser;
	struct robotcar_frame frame;
	const uint8_t bytes[] = {
		ROBOTCAR_PTO_HEAD, ROBOTCAR_PTO_DEVICE_ID,
		0x05, ROBOTCAR_FUNC_BEEP, 0x34, 0x12, 0x4d,
	};
	enum robotcar_protocol_result result = ROBOTCAR_PROTOCOL_WAITING;

	robotcar_protocol_parser_init(&parser, ROBOTCAR_PTO_DEVICE_ID);
	for (size_t i = 0; i < sizeof(bytes); i++) {
		result = robotcar_protocol_parse_byte(&parser, bytes[i], &frame);
	}

	zassert_equal(result, ROBOTCAR_PROTOCOL_FRAME_READY);
	zassert_equal(frame.device_id, ROBOTCAR_PTO_DEVICE_ID);
	zassert_equal(frame.function, ROBOTCAR_FUNC_BEEP);
	zassert_equal(frame.payload_len, 2);
	zassert_mem_equal(frame.payload, ((uint8_t[]){0x34, 0x12}), 2);
}

ZTEST(protocol, test_reject_bad_checksum)
{
	struct robotcar_protocol_parser parser;
	struct robotcar_frame frame;
	const uint8_t bytes[] = {
		ROBOTCAR_PTO_HEAD, ROBOTCAR_PTO_DEVICE_ID,
		0x03, ROBOTCAR_FUNC_VERSION, 0x00,
	};
	enum robotcar_protocol_result result = ROBOTCAR_PROTOCOL_WAITING;

	robotcar_protocol_parser_init(&parser, ROBOTCAR_PTO_DEVICE_ID);
	for (size_t i = 0; i < sizeof(bytes); i++) {
		result = robotcar_protocol_parse_byte(&parser, bytes[i], &frame);
	}

	zassert_equal(result, ROBOTCAR_PROTOCOL_FRAME_DROPPED);
}

ZTEST(protocol, test_pack_serial_frame)
{
	uint8_t out[8];
	const uint8_t payload[] = {0x34, 0x12};
	const int len = robotcar_protocol_pack_serial(ROBOTCAR_PTO_DEVICE_ID,
						     ROBOTCAR_FUNC_BEEP, payload,
						     sizeof(payload), out, sizeof(out));
	const uint8_t expected[] = {
		ROBOTCAR_PTO_HEAD, ROBOTCAR_PTO_DEVICE_ID,
		0x05, ROBOTCAR_FUNC_BEEP, 0x34, 0x12, 0x4d,
	};

	zassert_equal(len, sizeof(expected));
	zassert_mem_equal(out, expected, sizeof(expected));
}

ZTEST(protocol, test_can_parse_and_pack)
{
	uint8_t packed[ROBOTCAR_CAN_DLC];
	const uint8_t payload[ROBOTCAR_CAN_PAYLOAD_SIZE] = {0x01, 0x02, 0x03, 0x04, 0x05};
	struct robotcar_frame frame;

	zassert_equal(robotcar_protocol_pack_can(ROBOTCAR_FUNC_RGB, payload, packed),
		      ROBOTCAR_CAN_DLC);
	zassert_true(robotcar_protocol_parse_can(packed, &frame));
	zassert_equal(frame.device_id, ROBOTCAR_PTO_DEVICE_ID);
	zassert_equal(frame.function, ROBOTCAR_FUNC_RGB);
	zassert_equal(frame.payload_len, ROBOTCAR_CAN_PAYLOAD_SIZE);
	zassert_mem_equal(frame.payload, payload, ROBOTCAR_CAN_PAYLOAD_SIZE);
}

ZTEST_SUITE(protocol, NULL, NULL, NULL, NULL, NULL);
