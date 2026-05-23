#include <zephyr/ztest.h>

#include "robotcar/button.h"

ZTEST(button, test_init_starts_released)
{
	struct robotcar_button_state button;

	robotcar_button_init(&button);

	zassert_equal(button.pressed_ticks, 0);
	zassert_false(button.short_reported);
	zassert_false(button.long_reported);
}

ZTEST(button, test_short_press_requires_two_pressed_ticks)
{
	struct robotcar_button_state button;

	robotcar_button_init(&button);

	zassert_equal(robotcar_button_update(&button, true), ROBOTCAR_BUTTON_EVENT_NONE);
	zassert_equal(robotcar_button_update(&button, true),
		      ROBOTCAR_BUTTON_EVENT_SHORT_PRESS);
	zassert_equal(robotcar_button_update(&button, true), ROBOTCAR_BUTTON_EVENT_NONE);
}

ZTEST(button, test_release_resets_short_press_latch)
{
	struct robotcar_button_state button;

	robotcar_button_init(&button);

	(void)robotcar_button_update(&button, true);
	(void)robotcar_button_update(&button, true);
	zassert_equal(robotcar_button_update(&button, false), ROBOTCAR_BUTTON_EVENT_NONE);
	(void)robotcar_button_update(&button, true);

	zassert_equal(robotcar_button_update(&button, true),
		      ROBOTCAR_BUTTON_EVENT_SHORT_PRESS);
}

ZTEST(button, test_one_tick_bounce_is_ignored)
{
	struct robotcar_button_state button;

	robotcar_button_init(&button);

	zassert_equal(robotcar_button_update(&button, true), ROBOTCAR_BUTTON_EVENT_NONE);
	zassert_equal(robotcar_button_update(&button, false), ROBOTCAR_BUTTON_EVENT_NONE);
	zassert_equal(robotcar_button_update(&button, true), ROBOTCAR_BUTTON_EVENT_NONE);
}

ZTEST(button, test_long_press_fires_once_after_ten_seconds)
{
	struct robotcar_button_state button;
	uint8_t event = ROBOTCAR_BUTTON_EVENT_NONE;

	robotcar_button_init(&button);
	for (size_t i = 0; i < ROBOTCAR_BUTTON_LONG_PRESS_TICKS; i++) {
		event = robotcar_button_update(&button, true);
	}

	zassert_equal(event, ROBOTCAR_BUTTON_EVENT_LONG_PRESS);
	zassert_equal(robotcar_button_update(&button, true), ROBOTCAR_BUTTON_EVENT_NONE);
}

ZTEST(button, test_null_state_is_safe)
{
	robotcar_button_init(NULL);
	zassert_equal(robotcar_button_update(NULL, true), ROBOTCAR_BUTTON_EVENT_NONE);
}

ZTEST_SUITE(button, NULL, NULL, NULL, NULL, NULL);
