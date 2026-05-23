#include <zephyr/ztest.h>

#include "robotcar/control_service.h"

#define EPSILON 0.001f

ZTEST(control_service, test_init_uses_settings_pid_gains)
{
	struct robotcar_settings settings;
	struct robotcar_control_service service;

	robotcar_settings_defaults(&settings);
	settings.motor_pid.kp = 1.2f;
	robotcar_control_service_init(&service, &settings);

	zassert_equal(service.car_type, ROBOTCAR_CAR_SUNRISE);
	zassert_within(service.motor_pid[0].kp, 1.2f, EPSILON);
	zassert_within(service.motor_pid[3].ki, ROBOTCAR_PID_SUNRISE_KI,
		       EPSILON);
	zassert_within(service.yaw_pid.kp, settings.yaw_pid.kp, EPSILON);
}

ZTEST(control_service, test_set_motion_updates_wheel_targets)
{
	struct robotcar_control_service service;

	robotcar_control_service_init(&service, NULL);
	zassert_ok(robotcar_control_service_set_motion(
		&service, (struct robotcar_motion_command){ .vx = 500 }));

	for (int i = 0; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
		zassert_within(service.wheel_target[i], 500.0f, EPSILON);
	}
}

ZTEST(control_service, test_encoder_update_runs_incremental_pid)
{
	struct robotcar_control_service service;
	int16_t pwm[ROBOTCAR_MOTION_MOTOR_COUNT];
	const float target[ROBOTCAR_MOTION_MOTOR_COUNT] = {100.0f, 0.0f, 0.0f,
							   0.0f};
	const int32_t offsets[ROBOTCAR_MOTION_MOTOR_COUNT] = {0};

	robotcar_control_service_init(&service, NULL);
	zassert_ok(robotcar_control_service_set_wheel_targets(&service, target));
	zassert_ok(robotcar_control_service_update_from_encoders(&service, offsets,
								 100.0f, pwm));

	zassert_true(pwm[0] > 0);
	zassert_equal(pwm[1], 0);
}

ZTEST(control_service, test_pid_output_does_not_reverse_against_nonzero_target)
{
	struct robotcar_control_service service;
	int16_t pwm[ROBOTCAR_MOTION_MOTOR_COUNT];
	const float target[ROBOTCAR_MOTION_MOTOR_COUNT] = {100.0f, -100.0f, 0.0f,
							   0.0f};

	robotcar_control_service_init(&service, NULL);
	zassert_ok(robotcar_control_service_set_wheel_targets(&service, target));
	zassert_ok(robotcar_control_service_update_from_encoders(
		&service, (int32_t[ROBOTCAR_MOTION_MOTOR_COUNT]){0}, 100.0f,
		pwm));
	zassert_ok(robotcar_control_service_update_from_encoders(
		&service, (int32_t[ROBOTCAR_MOTION_MOTOR_COUNT]){60, -60, 0, 0},
		100.0f, pwm));

	zassert_equal(pwm[0], 0);
	zassert_equal(pwm[1], 0);
	zassert_equal(pwm[2], 0);
}

ZTEST(control_service, test_sunrise_pid_output_uses_smaller_limit)
{
	struct robotcar_settings settings;
	struct robotcar_control_service service;
	int16_t pwm[ROBOTCAR_MOTION_MOTOR_COUNT];
	const float target[ROBOTCAR_MOTION_MOTOR_COUNT] = {10000.0f, 0.0f, 0.0f,
							   0.0f};
	const int32_t offsets[ROBOTCAR_MOTION_MOTOR_COUNT] = {0};

	robotcar_settings_defaults(&settings);
	robotcar_settings_apply_car_type(&settings, ROBOTCAR_CAR_SUNRISE);
	robotcar_control_service_init(&service, &settings);
	zassert_ok(robotcar_control_service_set_wheel_targets(&service, target));
	zassert_ok(robotcar_control_service_update_from_encoders(&service, offsets,
								 100.0f, pwm));

	zassert_equal(pwm[0], (int16_t)ROBOTCAR_PID_OUTPUT_LIMIT_SUNRISE);
}

ZTEST(control_service, test_yaw_adjust_offsets_mecanum_wheel_targets)
{
	struct robotcar_settings settings;
	struct robotcar_control_service service;

	robotcar_settings_defaults(&settings);
	settings.yaw_pid = (struct robotcar_pid_gains){ .kp = 1.0f };
	robotcar_control_service_init(&service, &settings);
	zassert_ok(robotcar_control_service_set_motion(
		&service, (struct robotcar_motion_command){ .vx = 500 }));
	zassert_ok(robotcar_control_service_set_yaw_adjust(&service, true, 0.0f));
	zassert_ok(robotcar_control_service_update_yaw_adjust(&service, 0.1f));

	zassert_within(service.wheel_target[0], 550.0f, EPSILON);
	zassert_within(service.wheel_target[1], 550.0f, EPSILON);
	zassert_within(service.wheel_target[2], 450.0f, EPSILON);
	zassert_within(service.wheel_target[3], 450.0f, EPSILON);
}

ZTEST(control_service, test_yaw_adjust_clamps_output)
{
	struct robotcar_settings settings;
	struct robotcar_control_service service;

	robotcar_settings_defaults(&settings);
	settings.yaw_pid = (struct robotcar_pid_gains){ .kp = 10.0f };
	robotcar_control_service_init(&service, &settings);
	zassert_ok(robotcar_control_service_set_motion(
		&service, (struct robotcar_motion_command){ .vx = 600 }));
	zassert_ok(robotcar_control_service_set_yaw_adjust(&service, true, 0.0f));
	zassert_ok(robotcar_control_service_update_yaw_adjust(&service, 1.0f));

	zassert_within(service.wheel_target[0], 914.159f, 0.01f);
	zassert_within(service.wheel_target[2], 285.841f, 0.01f);
}

ZTEST(control_service, test_yaw_adjust_is_disabled_for_spin_and_ackerman)
{
	struct robotcar_settings settings;
	struct robotcar_control_service service;

	robotcar_settings_defaults(&settings);
	settings.yaw_pid = (struct robotcar_pid_gains){ .kp = 1.0f };
	robotcar_control_service_init(&service, &settings);
	zassert_ok(robotcar_control_service_set_motion(
		&service, (struct robotcar_motion_command){ .vz = 1000 }));
	zassert_ok(robotcar_control_service_set_yaw_adjust(&service, true, 0.0f));
	zassert_equal(robotcar_control_service_update_yaw_adjust(&service, 0.1f),
		      -1);

	settings.car_type = ROBOTCAR_CAR_ACKERMAN;
	robotcar_control_service_init(&service, &settings);
	zassert_ok(robotcar_control_service_set_motion(
		&service, (struct robotcar_motion_command){ .vx = 500 }));
	zassert_ok(robotcar_control_service_set_yaw_adjust(&service, true, 0.0f));
	zassert_equal(robotcar_control_service_update_yaw_adjust(&service, 0.1f),
		      -1);
}

ZTEST_SUITE(control_service, NULL, NULL, NULL, NULL, NULL);
