#include <zephyr/ztest.h>

#include "robotcar/rgb.h"

ZTEST(rgb, test_init_clears_pixels_and_sets_legacy_defaults)
{
	struct robotcar_rgb_state state;

	robotcar_rgb_init(&state);

	zassert_equal(state.effect, ROBOTCAR_RGB_NO_EFFECT);
	zassert_equal(state.speed, ROBOTCAR_RGB_DEFAULT_SPEED);
	zassert_equal(state.breathing_color, 1);
	for (size_t i = 0; i < ROBOTCAR_RGB_COUNT; i++) {
		zassert_equal(state.pixel[i].red, 0);
		zassert_equal(state.pixel[i].green, 0);
		zassert_equal(state.pixel[i].blue, 0);
	}
}

ZTEST(rgb, test_set_color_supports_single_pixel_and_all_selector)
{
	struct robotcar_rgb_state state;

	robotcar_rgb_init(&state);

	zassert_equal(robotcar_rgb_set_color(&state, 2, 1, 2, 3), 0);
	zassert_equal(state.pixel[2].red, 1);
	zassert_equal(state.pixel[2].green, 2);
	zassert_equal(state.pixel[2].blue, 3);
	zassert_equal(state.pixel[1].red, 0);

	zassert_equal(robotcar_rgb_set_color(&state, ROBOTCAR_RGB_ALL, 4, 5, 6), 0);
	for (size_t i = 0; i < ROBOTCAR_RGB_COUNT; i++) {
		zassert_equal(state.pixel[i].red, 4);
		zassert_equal(state.pixel[i].green, 5);
		zassert_equal(state.pixel[i].blue, 6);
	}
	zassert_equal(robotcar_rgb_set_color(&state, ROBOTCAR_RGB_COUNT, 1, 2, 3),
		      -1);
}

ZTEST(rgb, test_set_effect_validates_effect_and_speed)
{
	struct robotcar_rgb_state state;

	robotcar_rgb_init(&state);

	zassert_equal(robotcar_rgb_set_effect(&state, ROBOTCAR_RGB_BREATHING, 3), 0);
	zassert_equal(state.effect, ROBOTCAR_RGB_BREATHING);
	zassert_equal(state.speed, 3);
	zassert_equal(robotcar_rgb_set_effect(&state, ROBOTCAR_RGB_MAX_EFFECT, 4),
		      -1);
	zassert_equal(robotcar_rgb_set_effect(&state, ROBOTCAR_RGB_MARQUEE, 11),
		      -1);
	zassert_equal(state.effect, ROBOTCAR_RGB_BREATHING);
}

ZTEST(rgb, test_breathing_tick_updates_selected_color_after_speed_threshold)
{
	struct robotcar_rgb_state state;

	robotcar_rgb_init(&state);
	zassert_equal(robotcar_rgb_set_effect(&state, ROBOTCAR_RGB_BREATHING, 1), 0);
	zassert_equal(robotcar_rgb_set_breathing_color(&state, 2), 0);

	zassert_false(robotcar_rgb_tick(&state));
	zassert_true(robotcar_rgb_tick(&state));
	zassert_equal(state.pixel[0].red, 0);
	zassert_equal(state.pixel[0].green, 0);
	zassert_equal(state.pixel[0].blue, 0);
	zassert_equal(state.breathing_level, 2);
	zassert_true(robotcar_rgb_tick(&state));
	zassert_equal(state.pixel[0].blue, 2);
}

ZTEST(rgb, test_battery_display_matches_legacy_thresholds)
{
	struct robotcar_rgb_state state;

	robotcar_rgb_init(&state);

	zassert_equal(robotcar_rgb_show_battery(&state, ROBOTCAR_CAR_MECANUM, 131),
		      0);
	zassert_equal(state.pixel[0].red, 255);
	zassert_equal(state.pixel[0].green, 0);

	zassert_equal(robotcar_rgb_show_battery(&state, ROBOTCAR_CAR_MECANUM, 99),
		      0);
	zassert_equal(state.pixel[0].red, 150);
	zassert_equal(state.pixel[2].red, 150);
	zassert_equal(state.pixel[3].red, 0);

	zassert_equal(robotcar_rgb_show_battery(&state, ROBOTCAR_CAR_SUNRISE, 69),
		      0);
	zassert_equal(state.pixel[0].red, 150);
	zassert_equal(state.pixel[2].red, 150);
	zassert_equal(state.pixel[3].red, 0);
}

ZTEST(rgb, test_null_state_is_rejected)
{
	robotcar_rgb_init(NULL);
	robotcar_rgb_clear(NULL);
	zassert_equal(robotcar_rgb_set_color(NULL, 0, 1, 2, 3), -1);
	zassert_equal(robotcar_rgb_set_effect(NULL, ROBOTCAR_RGB_BREATHING, 1), -1);
	zassert_equal(robotcar_rgb_set_breathing_color(NULL, 1), -1);
	zassert_false(robotcar_rgb_tick(NULL));
	zassert_equal(robotcar_rgb_show_battery(NULL, ROBOTCAR_CAR_MECANUM, 120),
		      -1);
}

ZTEST_SUITE(rgb, NULL, NULL, NULL, NULL, NULL);
