#include <string.h>

#include <zephyr/ztest.h>

#include "robotcar/sbus.h"

static void encode_sbus(uint16_t channels[16], uint8_t flags,
			uint8_t raw[ROBOTCAR_SBUS_FRAME_SIZE])
{
	memset(raw, 0, ROBOTCAR_SBUS_FRAME_SIZE);
	raw[0] = ROBOTCAR_SBUS_START;
	raw[23] = flags;
	raw[24] = ROBOTCAR_SBUS_END;

	for (int ch = 0; ch < 16; ch++) {
		const uint16_t value = channels[ch] & 0x07ffu;
		const int bit_index = ch * 11;

		for (int bit = 0; bit < 11; bit++) {
			if ((value & (1u << bit)) != 0u) {
				const int target = 1 + ((bit_index + bit) / 8);
				const int offset = (bit_index + bit) % 8;

				raw[target] |= (uint8_t)(1u << offset);
			}
		}
	}
}

static void fill_channels(uint16_t channels[16], uint16_t value)
{
	for (int i = 0; i < 16; i++) {
		channels[i] = value;
	}
}

ZTEST(sbus, test_parse_standard_frame_channels)
{
	uint8_t raw[ROBOTCAR_SBUS_FRAME_SIZE];
	uint16_t channels[16];
	struct robotcar_sbus_frame frame;

	fill_channels(channels, ROBOTCAR_SBUS_MIDDLE_VALUE);
	channels[0] = 1200;
	channels[2] = 800;
	channels[3] = 1100;
	encode_sbus(channels, 0, raw);

	zassert_true(robotcar_sbus_parse_frame(raw, &frame));
	zassert_equal(frame.signal, ROBOTCAR_SBUS_SIGNAL_OK);
	zassert_equal(frame.channels[0], 1200);
	zassert_equal(frame.channels[2], 800);
	zassert_equal(frame.channels[3], 1100);
}

ZTEST(sbus, test_failsafe_flags_center_primary_channels)
{
	uint8_t raw[ROBOTCAR_SBUS_FRAME_SIZE];
	uint16_t channels[16];
	struct robotcar_sbus_frame frame;

	fill_channels(channels, 1200);
	encode_sbus(channels, BIT(2), raw);

	zassert_true(robotcar_sbus_parse_frame(raw, &frame));
	zassert_equal(frame.signal, ROBOTCAR_SBUS_SIGNAL_LOST);
	for (int i = 0; i < 4; i++) {
		zassert_equal(frame.channels[i], ROBOTCAR_SBUS_MIDDLE_VALUE);
	}
}

ZTEST(sbus, test_stream_parser_resyncs_after_noise)
{
	uint8_t raw[ROBOTCAR_SBUS_FRAME_SIZE];
	uint16_t channels[16];
	struct robotcar_sbus_parser parser;
	struct robotcar_sbus_frame frame;
	enum robotcar_sbus_result result = ROBOTCAR_SBUS_WAITING;

	fill_channels(channels, ROBOTCAR_SBUS_MIDDLE_VALUE);
	channels[1] = 777;
	encode_sbus(channels, 0, raw);

	robotcar_sbus_parser_init(&parser);
	zassert_equal(robotcar_sbus_parse_byte(&parser, 0x55, &frame),
		      ROBOTCAR_SBUS_WAITING);
	for (size_t i = 0; i < sizeof(raw); i++) {
		result = robotcar_sbus_parse_byte(&parser, raw[i], &frame);
	}

	zassert_equal(result, ROBOTCAR_SBUS_FRAME_READY);
	zassert_equal(frame.channels[1], 777);
}

ZTEST(sbus, test_stream_parser_drops_bad_end_byte)
{
	uint8_t raw[ROBOTCAR_SBUS_FRAME_SIZE];
	uint16_t channels[16];
	struct robotcar_sbus_parser parser;
	struct robotcar_sbus_frame frame;
	enum robotcar_sbus_result result = ROBOTCAR_SBUS_WAITING;

	fill_channels(channels, ROBOTCAR_SBUS_MIDDLE_VALUE);
	encode_sbus(channels, 0, raw);
	raw[24] = 0x04;

	robotcar_sbus_parser_init(&parser);
	for (size_t i = 0; i < sizeof(raw); i++) {
		result = robotcar_sbus_parse_byte(&parser, raw[i], &frame);
	}

	zassert_equal(result, ROBOTCAR_SBUS_FRAME_DROPPED);
}

ZTEST(sbus, test_maps_channels_to_mecanum_motion_command)
{
	uint8_t raw[ROBOTCAR_SBUS_FRAME_SIZE];
	uint16_t channels[16];
	struct robotcar_sbus_frame frame;
	struct robotcar_motion_command command;

	fill_channels(channels, ROBOTCAR_SBUS_MIDDLE_VALUE);
	channels[0] = 1200;
	channels[2] = 800;
	channels[3] = 1100;
	encode_sbus(channels, 0, raw);

	zassert_true(robotcar_sbus_parse_frame(raw, &frame));
	zassert_ok(robotcar_sbus_to_motion(ROBOTCAR_CAR_MECANUM, &frame, &command));
	zassert_equal(command.vx, 240);
	zassert_equal(command.vy, 120);
	zassert_equal(command.vz, 1000);
}

ZTEST(sbus, test_maps_channels_to_ackerman_motion_command)
{
	uint8_t raw[ROBOTCAR_SBUS_FRAME_SIZE];
	uint16_t channels[16];
	struct robotcar_sbus_frame frame;
	struct robotcar_motion_command command;

	fill_channels(channels, ROBOTCAR_SBUS_MIDDLE_VALUE);
	channels[0] = 1180;
	channels[2] = 900;
	encode_sbus(channels, 0, raw);

	zassert_true(robotcar_sbus_parse_frame(raw, &frame));
	zassert_ok(robotcar_sbus_to_motion(ROBOTCAR_CAR_ACKERMAN, &frame, &command));
	zassert_equal(command.vx, 230);
	zassert_equal(command.vy, 10);
	zassert_equal(command.vz, 0);
}

ZTEST_SUITE(sbus, NULL, NULL, NULL, NULL, NULL);
