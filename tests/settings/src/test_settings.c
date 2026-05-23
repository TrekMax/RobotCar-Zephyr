#include <zephyr/ztest.h>

#include "robotcar/settings.h"

#define EPSILON 0.001f

ZTEST(settings, test_defaults_match_current_board_reset_values)
{
	struct robotcar_settings settings;

	robotcar_settings_defaults(&settings);

	zassert_equal(settings.version, ROBOTCAR_SETTINGS_VERSION);
	zassert_equal(settings.car_type, ROBOTCAR_CAR_SUNRISE);
	zassert_true(settings.auto_report);
	zassert_within(settings.motor_pid.kp, ROBOTCAR_PID_SUNRISE_KP, EPSILON);
	zassert_within(settings.motor_pid.ki, ROBOTCAR_PID_SUNRISE_KI, EPSILON);
	zassert_within(settings.motor_pid.kd, ROBOTCAR_PID_SUNRISE_KD, EPSILON);
	zassert_within(settings.yaw_pid.kp, ROBOTCAR_PID_YAW_DEF_KP, EPSILON);
	zassert_equal(settings.ackerman_default_angle,
		      ROBOTCAR_ACKERMAN_DEFAULT_ANGLE);
	zassert_equal(settings.arm_median[4], ROBOTCAR_BUS_SERVO_MID_VAL_ID5);
	zassert_equal(settings.arm_median[5], ROBOTCAR_BUS_SERVO_MID_VAL_ID6);
}

ZTEST(settings, test_sanitize_recovers_invalid_persisted_values)
{
	struct robotcar_settings settings = {
		.version = 0xffff,
		.car_type = ROBOTCAR_CAR_TYPE_NONE,
		.auto_report = true,
		.motor_pid = { .kp = 99.0f, .ki = 0.0f, .kd = 0.0f },
		.yaw_pid = { .kp = 0.0f, .ki = 11.0f, .kd = 0.0f },
		.arm_median = { 2000, 0, 2000, 5000, 2000, 2000 },
		.ackerman_default_angle = 181,
		.test_mode = 7,
	};

	robotcar_settings_sanitize(&settings);

	zassert_equal(settings.version, ROBOTCAR_SETTINGS_VERSION);
	zassert_equal(settings.car_type, ROBOTCAR_CAR_SUNRISE);
	zassert_within(settings.motor_pid.kp, ROBOTCAR_PID_SUNRISE_KP, EPSILON);
	zassert_within(settings.yaw_pid.ki, ROBOTCAR_PID_YAW_DEF_KI, EPSILON);
	zassert_equal(settings.arm_median[1], ROBOTCAR_BUS_SERVO_MEDIAN_VALUE);
	zassert_equal(settings.arm_median[3], ROBOTCAR_BUS_SERVO_MEDIAN_VALUE);
	zassert_equal(settings.ackerman_default_angle,
		      ROBOTCAR_ACKERMAN_DEFAULT_ANGLE);
	zassert_equal(settings.test_mode, 0);
}

ZTEST(settings, test_apply_car_type_switches_sunrise_pid_defaults)
{
	struct robotcar_settings settings;

	robotcar_settings_defaults(&settings);
	robotcar_settings_apply_car_type(&settings, ROBOTCAR_CAR_SUNRISE);

	zassert_equal(settings.car_type, ROBOTCAR_CAR_SUNRISE);
	zassert_within(settings.motor_pid.kp, ROBOTCAR_PID_SUNRISE_KP, EPSILON);
	zassert_within(settings.motor_pid.ki, ROBOTCAR_PID_SUNRISE_KI, EPSILON);
	zassert_within(settings.motor_pid.kd, ROBOTCAR_PID_SUNRISE_KD, EPSILON);
}

ZTEST(settings, test_sunrise_motor_pid_uses_hardware_tuned_defaults)
{
	struct robotcar_settings settings;

	robotcar_settings_defaults(&settings);

	zassert_within(settings.motor_pid.kp, 0.8f, EPSILON);
	zassert_within(settings.motor_pid.ki, 0.02f, EPSILON);
	zassert_within(settings.motor_pid.kd, 0.1f, EPSILON);
}

ZTEST(settings, test_pid_gain_encoding_uses_milli_units)
{
	zassert_equal(robotcar_settings_encode_gain(0.8f), 800);
	zassert_equal(robotcar_settings_encode_gain(0.06f), 60);
	zassert_within(robotcar_settings_decode_gain(400), 0.4f, EPSILON);
	zassert_equal(robotcar_settings_encode_gain(-1.0f), 0);
}

ZTEST_SUITE(settings, NULL, NULL, NULL, NULL, NULL);
