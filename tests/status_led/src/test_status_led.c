#include <zephyr/ztest.h>

#include "robotcar/status_led.h"

ZTEST(status_led, test_init_matches_legacy_power_on_state)
{
	struct robotcar_status_led_state led;

	robotcar_status_led_init(&led);

	zassert_true(robotcar_status_led_status_on(&led));
	zassert_true(robotcar_status_led_system_on(&led));
	zassert_equal(led.heartbeat_count, 0);
}

ZTEST(status_led, test_heartbeat_sequence_matches_legacy_double_flash)
{
	struct robotcar_status_led_state led;

	robotcar_status_led_init(&led);

	zassert_true(robotcar_status_led_tick_100ms(&led));
	zassert_false(robotcar_status_led_status_on(&led));
	zassert_true(robotcar_status_led_tick_100ms(&led));
	zassert_true(robotcar_status_led_status_on(&led));
	zassert_true(robotcar_status_led_tick_100ms(&led));
	zassert_false(robotcar_status_led_status_on(&led));

	for (uint8_t tick = 4; tick <= 30; tick++) {
		zassert_false(robotcar_status_led_tick_100ms(&led));
		zassert_false(robotcar_status_led_status_on(&led));
	}

	zassert_true(robotcar_status_led_tick_100ms(&led));
	zassert_true(robotcar_status_led_status_on(&led));
}

ZTEST(status_led, test_null_state_is_safe)
{
	robotcar_status_led_init(NULL);

	zassert_false(robotcar_status_led_tick_100ms(NULL));
	zassert_false(robotcar_status_led_status_on(NULL));
	zassert_false(robotcar_status_led_system_on(NULL));
}

ZTEST_SUITE(status_led, NULL, NULL, NULL, NULL, NULL);
