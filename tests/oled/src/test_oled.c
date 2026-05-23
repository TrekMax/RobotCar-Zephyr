#include <zephyr/ztest.h>

#include "robotcar/oled.h"

ZTEST(oled, test_init_starts_without_active_page)
{
	struct robotcar_oled_state oled;

	robotcar_oled_init(&oled);

	zassert_equal(oled.flag, ROBOTCAR_OLED_FLAG_MAX);
	zassert_equal(robotcar_oled_tick_10ms(&oled), ROBOTCAR_OLED_EVENT_NONE);
}

ZTEST(oled, test_no_display_flag_clears_once)
{
	struct robotcar_oled_state oled;

	robotcar_oled_init(&oled);
	zassert_equal(robotcar_oled_set_flag(&oled, ROBOTCAR_OLED_FLAG_NO_DISPLAY), 0);

	zassert_equal(robotcar_oled_tick_10ms(&oled), ROBOTCAR_OLED_EVENT_CLEAR);
	zassert_equal(oled.flag, ROBOTCAR_OLED_FLAG_MAX);
	zassert_equal(robotcar_oled_tick_10ms(&oled), ROBOTCAR_OLED_EVENT_NONE);
}

ZTEST(oled, test_imu_page_refreshes_every_50ms)
{
	struct robotcar_oled_state oled;

	robotcar_oled_init(&oled);
	zassert_equal(robotcar_oled_set_flag(&oled, ROBOTCAR_OLED_FLAG_IMU), 0);
	for (uint8_t tick = 0; tick < 4; tick++) {
		zassert_equal(robotcar_oled_tick_10ms(&oled), ROBOTCAR_OLED_EVENT_NONE);
	}
	zassert_equal(robotcar_oled_tick_10ms(&oled), ROBOTCAR_OLED_EVENT_REFRESH);
}

ZTEST(oled, test_voltage_page_refreshes_every_second)
{
	struct robotcar_oled_state oled;

	robotcar_oled_init(&oled);
	zassert_equal(robotcar_oled_set_flag(&oled, ROBOTCAR_OLED_FLAG_VOLTAGE), 0);
	for (uint8_t tick = 0; tick < 99; tick++) {
		zassert_equal(robotcar_oled_tick_10ms(&oled), ROBOTCAR_OLED_EVENT_NONE);
	}
	zassert_equal(robotcar_oled_tick_10ms(&oled), ROBOTCAR_OLED_EVENT_REFRESH);
}

ZTEST(oled, test_invalid_flag_requests_clear)
{
	struct robotcar_oled_state oled;

	robotcar_oled_init(&oled);

	zassert_equal(robotcar_oled_set_flag(&oled, 99), -1);
	zassert_equal(oled.flag, ROBOTCAR_OLED_FLAG_NO_DISPLAY);
	zassert_equal(robotcar_oled_tick_10ms(&oled), ROBOTCAR_OLED_EVENT_CLEAR);
}

ZTEST(oled, test_null_state_is_safe)
{
	robotcar_oled_init(NULL);

	zassert_equal(robotcar_oled_set_flag(NULL, ROBOTCAR_OLED_FLAG_VOLTAGE), -1);
	zassert_equal(robotcar_oled_tick_10ms(NULL), ROBOTCAR_OLED_EVENT_NONE);
}

ZTEST_SUITE(oled, NULL, NULL, NULL, NULL, NULL);
