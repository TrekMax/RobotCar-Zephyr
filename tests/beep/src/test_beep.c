#include <zephyr/ztest.h>

#include "robotcar/beep.h"

ZTEST(beep, test_init_starts_off)
{
	struct robotcar_beep_state beep;

	robotcar_beep_init(&beep);

	zassert_false(robotcar_beep_is_on(&beep));
	zassert_equal(beep.mode, ROBOTCAR_BEEP_OFF);
}

ZTEST(beep, test_zero_turns_off_and_one_latches_on)
{
	struct robotcar_beep_state beep;

	robotcar_beep_init(&beep);
	robotcar_beep_set(&beep, 1);

	zassert_true(robotcar_beep_is_on(&beep));
	zassert_equal(beep.mode, ROBOTCAR_BEEP_ON_ALWAYS);

	robotcar_beep_set(&beep, 0);

	zassert_false(robotcar_beep_is_on(&beep));
	zassert_equal(beep.mode, ROBOTCAR_BEEP_OFF);
}

ZTEST(beep, test_timed_beep_uses_10ms_ticks)
{
	struct robotcar_beep_state beep;

	robotcar_beep_init(&beep);
	robotcar_beep_set(&beep, 35);

	zassert_true(robotcar_beep_is_on(&beep));
	zassert_equal(beep.mode, ROBOTCAR_BEEP_ON_DELAY);
	zassert_equal(beep.remaining_ticks, 3);

	zassert_false(robotcar_beep_tick_10ms(&beep));
	zassert_true(robotcar_beep_is_on(&beep));
	zassert_false(robotcar_beep_tick_10ms(&beep));
	zassert_true(robotcar_beep_is_on(&beep));
	zassert_true(robotcar_beep_tick_10ms(&beep));
	zassert_false(robotcar_beep_is_on(&beep));
}

ZTEST(beep, test_short_delay_is_ignored_like_legacy)
{
	struct robotcar_beep_state beep;

	robotcar_beep_init(&beep);
	robotcar_beep_set(&beep, 9);

	zassert_false(robotcar_beep_is_on(&beep));
	zassert_equal(beep.mode, ROBOTCAR_BEEP_OFF);
}

ZTEST(beep, test_null_state_is_safe)
{
	robotcar_beep_init(NULL);
	robotcar_beep_set(NULL, 100);
	zassert_false(robotcar_beep_tick_10ms(NULL));
	zassert_false(robotcar_beep_is_on(NULL));
}

ZTEST_SUITE(beep, NULL, NULL, NULL, NULL, NULL);
