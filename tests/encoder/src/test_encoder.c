#include <zephyr/ztest.h>

#include "robotcar/encoder.h"

ZTEST(encoder, test_delta_handles_forward_and_reverse_wrap)
{
	zassert_equal(robotcar_encoder_delta(4, 65530, 65536), 10);
	zassert_equal(robotcar_encoder_delta(65530, 4, 65536), -10);
	zassert_equal(robotcar_encoder_delta(1010, 1000, 65536), 10);
	zassert_equal(robotcar_encoder_delta(990, 1000, 65536), -10);
}

ZTEST(encoder, test_first_update_primes_without_offset)
{
	struct robotcar_encoder_state state;
	const uint32_t raw[4] = { 10, 20, 30, 40 };
	const uint32_t modulus[4] = { 65536, 65536, 65536, 65536 };

	robotcar_encoder_state_init(&state);
	zassert_ok(robotcar_encoder_update(&state, ROBOTCAR_CAR_SUNRISE, raw,
					   modulus));

	for (uint8_t i = 0u; i < 4u; i++) {
		zassert_equal(state.offset[i], 0);
		zassert_equal(state.total[i], 0);
	}
}

ZTEST(encoder, test_sunrise_direction_matches_legacy_firmware)
{
	struct robotcar_encoder_state state;
	const uint32_t first[4] = { 1000, 1000, 1000, 1000 };
	const uint32_t next[4] = { 1010, 1010, 990, 990 };
	const uint32_t modulus[4] = { 65536, 65536, 65536, 65536 };

	robotcar_encoder_state_init(&state);
	zassert_ok(robotcar_encoder_update(&state, ROBOTCAR_CAR_SUNRISE, first,
					   modulus));
	zassert_ok(robotcar_encoder_update(&state, ROBOTCAR_CAR_SUNRISE, next,
					   modulus));

	zassert_equal(state.offset[0], 10);
	zassert_equal(state.offset[1], -10);
	zassert_equal(state.offset[2], 10);
	zassert_equal(state.offset[3], -10);
	zassert_equal(state.total[0], 10);
	zassert_equal(state.total[1], -10);
	zassert_equal(state.total[2], 10);
	zassert_equal(state.total[3], -10);
}

ZTEST(encoder, test_non_sunrise_direction_matches_legacy_firmware)
{
	struct robotcar_encoder_state state;
	const uint32_t first[4] = { 1000, 1000, 1000, 1000 };
	const uint32_t next[4] = { 1010, 1010, 990, 990 };
	const uint32_t modulus[4] = { 65536, 65536, 65536, 65536 };

	robotcar_encoder_state_init(&state);
	zassert_ok(robotcar_encoder_update(&state, ROBOTCAR_CAR_MECANUM, first,
					   modulus));
	zassert_ok(robotcar_encoder_update(&state, ROBOTCAR_CAR_MECANUM, next,
					   modulus));

	zassert_equal(state.offset[0], -10);
	zassert_equal(state.offset[1], 10);
	zassert_equal(state.offset[2], -10);
	zassert_equal(state.offset[3], 10);
}

ZTEST_SUITE(encoder, NULL, NULL, NULL, NULL, NULL);
