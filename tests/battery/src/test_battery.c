#include <zephyr/ztest.h>

#include "robotcar/battery.h"

ZTEST(battery, test_thresholds_follow_legacy_car_types)
{
	zassert_equal(robotcar_battery_low_threshold(ROBOTCAR_CAR_MECANUM), 96);
	zassert_equal(robotcar_battery_over_threshold(ROBOTCAR_CAR_MECANUM), 130);
	zassert_equal(robotcar_battery_low_threshold(ROBOTCAR_CAR_SUNRISE), 65);
	zassert_equal(robotcar_battery_over_threshold(ROBOTCAR_CAR_SUNRISE), 85);
}

ZTEST(battery, test_adc_raw_to_voltage_z10_matches_legacy_formula)
{
	zassert_equal(robotcar_battery_adc_raw_to_z10(0), 0);
	zassert_equal(robotcar_battery_adc_raw_to_z10(2048), 66);
	zassert_equal(robotcar_battery_adc_raw_to_z10(4095), 132);
}

ZTEST(battery, test_normal_car_low_voltage_filters_65_to_85_range)
{
	struct robotcar_battery_monitor monitor;

	robotcar_battery_init(&monitor, ROBOTCAR_CAR_MECANUM);
	for (size_t i = 0; i < 30; i++) {
		zassert_equal(robotcar_battery_update(&monitor, 80),
			      ROBOTCAR_BATTERY_NORMAL);
	}

	zassert_true(monitor.system_enabled);
	zassert_equal(monitor.unusual_count, 0);
}

ZTEST(battery, test_normal_car_low_voltage_latches_after_legacy_count)
{
	struct robotcar_battery_monitor monitor;

	robotcar_battery_init(&monitor, ROBOTCAR_CAR_MECANUM);
	for (size_t i = 0; i < ROBOTCAR_BATTERY_UNUSUAL_LIMIT; i++) {
		zassert_equal(robotcar_battery_update(&monitor, 60),
			      ROBOTCAR_BATTERY_NORMAL);
	}
	zassert_equal(robotcar_battery_update(&monitor, 60), ROBOTCAR_BATTERY_LOW);
	zassert_false(monitor.system_enabled);
}

ZTEST(battery, test_sunrise_low_voltage_has_no_midrange_filter)
{
	struct robotcar_battery_monitor monitor;

	robotcar_battery_init(&monitor, ROBOTCAR_CAR_SUNRISE);
	for (size_t i = 0; i < ROBOTCAR_BATTERY_UNUSUAL_LIMIT; i++) {
		zassert_equal(robotcar_battery_update(&monitor, 64),
			      ROBOTCAR_BATTERY_NORMAL);
	}
	zassert_equal(robotcar_battery_update(&monitor, 64), ROBOTCAR_BATTERY_LOW);
}

ZTEST(battery, test_over_voltage_latches_after_legacy_count)
{
	struct robotcar_battery_monitor monitor;

	robotcar_battery_init(&monitor, ROBOTCAR_CAR_MECANUM);
	for (size_t i = 0; i < ROBOTCAR_BATTERY_UNUSUAL_LIMIT; i++) {
		zassert_equal(robotcar_battery_update(&monitor, 131),
			      ROBOTCAR_BATTERY_NORMAL);
	}
	zassert_equal(robotcar_battery_update(&monitor, 131),
		      ROBOTCAR_BATTERY_OVER_VOLTAGE);
	zassert_false(monitor.system_enabled);
}

ZTEST(battery, test_normal_voltage_resets_unusual_count)
{
	struct robotcar_battery_monitor monitor;

	robotcar_battery_init(&monitor, ROBOTCAR_CAR_MECANUM);
	for (size_t i = 0; i < 5; i++) {
		(void)robotcar_battery_update(&monitor, 131);
	}
	zassert_equal(monitor.unusual_count, 5);
	zassert_equal(robotcar_battery_update(&monitor, 120),
		      ROBOTCAR_BATTERY_NORMAL);
	zassert_equal(monitor.unusual_count, 0);
}

ZTEST(battery, test_fault_state_stays_latched_until_reinit)
{
	struct robotcar_battery_monitor monitor;

	robotcar_battery_init(&monitor, ROBOTCAR_CAR_MECANUM);
	for (size_t i = 0; i <= ROBOTCAR_BATTERY_UNUSUAL_LIMIT; i++) {
		(void)robotcar_battery_update(&monitor, 131);
	}

	zassert_equal(robotcar_battery_update(&monitor, 120),
		      ROBOTCAR_BATTERY_OVER_VOLTAGE);
	zassert_false(monitor.system_enabled);
}

ZTEST(battery, test_null_monitor_is_safe)
{
	zassert_equal(robotcar_battery_update(NULL, 120), ROBOTCAR_BATTERY_NORMAL);
	robotcar_battery_init(NULL, ROBOTCAR_CAR_MECANUM);
}

ZTEST_SUITE(battery, NULL, NULL, NULL, NULL, NULL);
