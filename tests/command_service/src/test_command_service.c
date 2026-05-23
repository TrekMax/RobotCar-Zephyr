#include <string.h>

#include <zephyr/ztest.h>

#include "robotcar/command_service.h"

#define EPSILON 0.001f

struct fake_io {
	uint16_t beep_ms;
	int16_t pwm[4];
	struct robotcar_motion_command motion;
	bool yaw_adjust;
	bool saved;
	uint8_t pwm_servo_index;
	uint8_t pwm_servo_angle;
	uint8_t pwm_servo_all[4];
	uint8_t rgb_effect;
	uint8_t rgb_speed;
	uint8_t rgb_color;
	uint8_t car_run_state;
	uint16_t car_run_speed;
	bool reset_state;
	uint8_t request_func;
	uint8_t request_param;
	enum robotcar_car_type request_car_type;
	bool can_rx_beep;
	uint8_t oled_flag;
	bool reset_flash;
	uint8_t test_mode;
	bool clear_yaw;
	uint8_t ackerman_default_angle;
	int8_t ackerman_steering_angle;
	bool ackerman_with_car;
	uint8_t bus_packet[ROBOTCAR_BUS_SERVO_SYNC_PACKET_SIZE];
	size_t bus_len;
};

static void fake_beep(void *user, uint16_t duration_ms)
{
	((struct fake_io *)user)->beep_ms = duration_ms;
}

static void fake_pwm(void *user, const int16_t pwm[4])
{
	memcpy(((struct fake_io *)user)->pwm, pwm, sizeof(((struct fake_io *)user)->pwm));
}

static void fake_pwm_servo(void *user, uint8_t index, uint8_t angle)
{
	struct fake_io *fake = user;

	fake->pwm_servo_index = index;
	fake->pwm_servo_angle = angle;
}

static void fake_pwm_servo_all(void *user, const uint8_t angles[4])
{
	memcpy(((struct fake_io *)user)->pwm_servo_all,
	       angles, sizeof(((struct fake_io *)user)->pwm_servo_all));
}

static void fake_motion(void *user, struct robotcar_motion_command command,
			bool yaw_adjust)
{
	((struct fake_io *)user)->motion = command;
	((struct fake_io *)user)->yaw_adjust = yaw_adjust;
}

static void fake_rgb_effect(void *user, uint8_t effect, uint8_t speed,
			    uint8_t color)
{
	struct fake_io *fake = user;

	fake->rgb_effect = effect;
	fake->rgb_speed = speed;
	fake->rgb_color = color;
}

static void fake_car_run(void *user, uint8_t state, uint16_t speed,
			 bool yaw_adjust)
{
	struct fake_io *fake = user;

	fake->car_run_state = state;
	fake->car_run_speed = speed;
	fake->yaw_adjust = yaw_adjust;
}

static void fake_reset_state(void *user)
{
	((struct fake_io *)user)->reset_state = true;
}

static void fake_request_data(void *user, uint8_t request, uint8_t param,
			      const struct robotcar_settings *settings)
{
	struct fake_io *fake = user;

	fake->request_func = request;
	fake->request_param = param;
	fake->request_car_type = settings->car_type;
}

static void fake_can_rx_beep(void *user, bool enabled)
{
	((struct fake_io *)user)->can_rx_beep = enabled;
}

static void fake_oled_flag(void *user, uint8_t flag)
{
	((struct fake_io *)user)->oled_flag = flag;
}

static void fake_reset_flash(void *user)
{
	((struct fake_io *)user)->reset_flash = true;
}

static void fake_test_mode(void *user, uint8_t mode)
{
	((struct fake_io *)user)->test_mode = mode;
}

static void fake_clear_yaw(void *user)
{
	((struct fake_io *)user)->clear_yaw = true;
}

static void fake_ackerman_default_angle(void *user, uint8_t angle)
{
	((struct fake_io *)user)->ackerman_default_angle = angle;
}

static void fake_ackerman_steering(void *user, int8_t angle, bool with_car)
{
	struct fake_io *fake = user;

	fake->ackerman_steering_angle = angle;
	fake->ackerman_with_car = with_car;
}

static int fake_bus_send(void *user, const uint8_t *data, size_t len)
{
	struct fake_io *fake = user;

	fake->bus_len = len;
	memcpy(fake->bus_packet, data, len);
	return 0;
}

static void fake_save(void *user, const struct robotcar_settings *settings)
{
	ARG_UNUSED(settings);
	((struct fake_io *)user)->saved = true;
}

static void setup_service(struct robotcar_command_service *service,
			  struct fake_io *fake)
{
	const struct robotcar_command_io io = {
		.user = fake,
		.set_beep = fake_beep,
		.set_pwm_servo = fake_pwm_servo,
		.set_pwm_servo_all = fake_pwm_servo_all,
		.set_rgb_effect = fake_rgb_effect,
		.set_motor_pwm = fake_pwm,
		.set_motion = fake_motion,
		.set_car_run = fake_car_run,
		.reset_state = fake_reset_state,
		.request_data = fake_request_data,
		.set_can_rx_beep = fake_can_rx_beep,
		.set_oled_flag = fake_oled_flag,
		.reset_flash = fake_reset_flash,
		.set_test_mode = fake_test_mode,
		.clear_yaw = fake_clear_yaw,
		.set_ackerman_default_angle = fake_ackerman_default_angle,
		.set_ackerman_steering = fake_ackerman_steering,
		.send_bus_servo = fake_bus_send,
		.save_settings = fake_save,
	};

	memset(fake, 0, sizeof(*fake));
	robotcar_command_service_init(service, NULL, &io);
}

ZTEST(command_service, test_beep_command_dispatches_duration)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame frame = {
		.function = ROBOTCAR_FUNC_BEEP,
		.payload_len = 2,
		.payload = {0x34, 0x12},
	};

	setup_service(&service, &fake);
	zassert_equal(robotcar_command_service_handle_frame(&service, &frame),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(fake.beep_ms, 0x1234);
}

ZTEST(command_service, test_motor_command_scales_percent_to_pwm)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame frame = {
		.function = ROBOTCAR_FUNC_MOTOR,
		.payload_len = 4,
		.payload = {100, (uint8_t)-100, 50, (uint8_t)-50},
	};

	setup_service(&service, &fake);
	robotcar_settings_apply_car_type(&service.settings, ROBOTCAR_CAR_MECANUM);
	zassert_equal(robotcar_command_service_handle_frame(&service, &frame),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(fake.pwm[0], 3600);
	zassert_equal(fake.pwm[1], -3600);
	zassert_equal(fake.pwm[2], 2600);
	zassert_equal(fake.pwm[3], -2600);
}

ZTEST(command_service, test_pwm_servo_commands_use_legacy_one_based_ids)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame single = {
		.function = ROBOTCAR_FUNC_PWM_SERVO,
		.payload_len = 2,
		.payload = {1, 45},
	};
	const struct robotcar_frame all = {
		.function = ROBOTCAR_FUNC_PWM_SERVO_ALL,
		.payload_len = 4,
		.payload = {0, 45, 90, 180},
	};

	setup_service(&service, &fake);
	zassert_equal(robotcar_command_service_handle_frame(&service, &single),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(fake.pwm_servo_index, 0);
	zassert_equal(fake.pwm_servo_angle, 45);
	zassert_equal(robotcar_command_service_handle_frame(&service, &all),
		      ROBOTCAR_COMMAND_OK);
	zassert_mem_equal(fake.pwm_servo_all, all.payload, 4);
}

ZTEST(command_service, test_ackerman_default_angle_updates_and_saves)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame frame = {
		.function = ROBOTCAR_FUNC_AKM_DEF_ANGLE,
		.payload_len = 3,
		.payload = {1, 100, ROBOTCAR_SAVE_VERIFY},
	};

	setup_service(&service, &fake);
	zassert_equal(robotcar_command_service_handle_frame(&service, &frame),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(service.settings.ackerman_default_angle, 100);
	zassert_equal(fake.ackerman_default_angle, 100);
	zassert_true(fake.saved);
}

ZTEST(command_service, test_ackerman_default_angle_rejects_invalid_angle)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame frame = {
		.function = ROBOTCAR_FUNC_AKM_DEF_ANGLE,
		.payload_len = 3,
		.payload = {1, 181, 0},
	};

	setup_service(&service, &fake);
	zassert_equal(robotcar_command_service_handle_frame(&service, &frame),
		      ROBOTCAR_COMMAND_BAD_PAYLOAD);
	zassert_equal(service.settings.ackerman_default_angle,
		      ROBOTCAR_ACKERMAN_DEFAULT_ANGLE);
	zassert_equal(fake.ackerman_default_angle, 0);
}

ZTEST(command_service, test_ackerman_steering_dispatches_legacy_ids)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame steer_only = {
		.function = ROBOTCAR_FUNC_AKM_STEER_ANGLE,
		.payload_len = 2,
		.payload = {1, (uint8_t)-30},
	};
	const struct robotcar_frame steer_with_car = {
		.function = ROBOTCAR_FUNC_AKM_STEER_ANGLE,
		.payload_len = 2,
		.payload = {0x81, 25},
	};

	setup_service(&service, &fake);
	zassert_equal(robotcar_command_service_handle_frame(&service, &steer_only),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(fake.ackerman_steering_angle, -30);
	zassert_false(fake.ackerman_with_car);

	zassert_equal(robotcar_command_service_handle_frame(&service, &steer_with_car),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(fake.ackerman_steering_angle, 25);
	zassert_true(fake.ackerman_with_car);
}

ZTEST(command_service, test_motor_command_adds_mecanum_dead_zone)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame frame = {
		.function = ROBOTCAR_FUNC_MOTOR,
		.payload_len = 4,
		.payload = {1, (uint8_t)-1, 0, 0},
	};

	setup_service(&service, &fake);
	robotcar_settings_apply_car_type(&service.settings, ROBOTCAR_CAR_MECANUM);
	zassert_equal(robotcar_command_service_handle_frame(&service, &frame),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(fake.pwm[0], 1620);
	zassert_equal(fake.pwm[1], -1620);
	zassert_equal(fake.pwm[2], 0);
	zassert_equal(fake.pwm[3], 0);
}

ZTEST(command_service, test_motor_command_uses_sunrise_dead_zone)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame frame = {
		.function = ROBOTCAR_FUNC_MOTOR,
		.payload_len = 4,
		.payload = {50, (uint8_t)-50, 100, (uint8_t)-100},
	};

	setup_service(&service, &fake);
	zassert_equal(robotcar_command_service_handle_frame(&service, &frame),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(fake.pwm[0], 2800);
	zassert_equal(fake.pwm[1], -2800);
	zassert_equal(fake.pwm[2], 3600);
	zassert_equal(fake.pwm[3], -3600);
}

ZTEST(command_service, test_motion_command_decodes_little_endian_vector)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame frame = {
		.function = ROBOTCAR_FUNC_MOTION,
		.payload_len = 7,
		.payload = {0x80, 0x34, 0x12, 0x78, 0x56, 0xbc, 0x9a},
	};

	setup_service(&service, &fake);
	zassert_equal(robotcar_command_service_handle_frame(&service, &frame),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(fake.motion.vx, 0x1234);
	zassert_equal(fake.motion.vy, 0x5678);
	zassert_equal(fake.motion.vz, (int16_t)0x9abc);
	zassert_true(fake.yaw_adjust);
}

ZTEST(command_service, test_rgb_effect_command_dispatches_optional_color)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame frame = {
		.function = ROBOTCAR_FUNC_RGB_EFFECT,
		.payload_len = 3,
		.payload = {7, 9, 4},
	};

	setup_service(&service, &fake);
	zassert_equal(robotcar_command_service_handle_frame(&service, &frame),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(fake.rgb_effect, 7);
	zassert_equal(fake.rgb_speed, 9);
	zassert_equal(fake.rgb_color, 4);
}

ZTEST(command_service, test_reset_state_requires_save_verify)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame ignored = {
		.function = ROBOTCAR_FUNC_RESET_STATE,
		.payload_len = 1,
		.payload = {0},
	};
	const struct robotcar_frame accepted = {
		.function = ROBOTCAR_FUNC_RESET_STATE,
		.payload_len = 1,
		.payload = {ROBOTCAR_SAVE_VERIFY},
	};

	setup_service(&service, &fake);
	zassert_equal(robotcar_command_service_handle_frame(&service, &ignored),
		      ROBOTCAR_COMMAND_OK);
	zassert_false(fake.reset_state);
	zassert_equal(robotcar_command_service_handle_frame(&service, &accepted),
		      ROBOTCAR_COMMAND_OK);
	zassert_true(fake.reset_state);
}

ZTEST(command_service, test_car_run_command_dispatches_legacy_state_speed)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame frame = {
		.function = ROBOTCAR_FUNC_CAR_RUN,
		.payload_len = 4,
		.payload = {0x80, 3, 0x34, 0x12},
	};

	setup_service(&service, &fake);
	zassert_equal(robotcar_command_service_handle_frame(&service, &frame),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(fake.car_run_state, 3);
	zassert_equal(fake.car_run_speed, 0x1234);
	zassert_true(fake.yaw_adjust);
}

ZTEST(command_service, test_pid_command_updates_settings_and_saves_on_verify)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame frame = {
		.function = ROBOTCAR_FUNC_SET_MOTOR_PID,
		.payload_len = 7,
		.payload = {0x20, 0x03, 0x3c, 0x00, 0xf4, 0x01,
			    ROBOTCAR_SAVE_VERIFY},
	};

	setup_service(&service, &fake);
	zassert_equal(robotcar_command_service_handle_frame(&service, &frame),
		      ROBOTCAR_COMMAND_OK);
	zassert_within(service.settings.motor_pid.kp, 0.8f, EPSILON);
	zassert_within(service.settings.motor_pid.ki, 0.06f, EPSILON);
	zassert_within(service.settings.motor_pid.kd, 0.5f, EPSILON);
	zassert_true(fake.saved);
}

ZTEST(command_service, test_car_type_command_applies_sunrise_defaults)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame frame = {
		.function = ROBOTCAR_FUNC_CAR_TYPE,
		.payload_len = 2,
		.payload = {ROBOTCAR_CAR_SUNRISE, ROBOTCAR_SAVE_VERIFY},
	};

	setup_service(&service, &fake);
	zassert_equal(robotcar_command_service_handle_frame(&service, &frame),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(service.settings.car_type, ROBOTCAR_CAR_SUNRISE);
	zassert_within(service.settings.motor_pid.kp, ROBOTCAR_PID_SUNRISE_KP,
		       EPSILON);
	zassert_true(fake.saved);
}

ZTEST(command_service, test_request_and_board_state_commands_dispatch_callbacks)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame request = {
		.function = ROBOTCAR_FUNC_REQUEST_DATA,
		.payload_len = 2,
		.payload = {ROBOTCAR_FUNC_VERSION, 0x05},
	};
	const struct robotcar_frame can_beep = {
		.function = ROBOTCAR_FUNC_CAN_RX_BEEP,
		.payload_len = 1,
		.payload = {1},
	};
	const struct robotcar_frame oled = {
		.function = ROBOTCAR_FUNC_OLED_FLAG,
		.payload_len = 1,
		.payload = {2},
	};

	setup_service(&service, &fake);
	zassert_equal(robotcar_command_service_handle_frame(&service, &request),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(fake.request_func, ROBOTCAR_FUNC_VERSION);
	zassert_equal(fake.request_param, 0x05);
	zassert_equal(fake.request_car_type, ROBOTCAR_CAR_SUNRISE);
	zassert_equal(robotcar_command_service_handle_frame(&service, &can_beep),
		      ROBOTCAR_COMMAND_OK);
	zassert_true(fake.can_rx_beep);
	zassert_equal(robotcar_command_service_handle_frame(&service, &oled),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(fake.oled_flag, 2);
}

ZTEST(command_service, test_maintenance_commands_require_verify)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame reset_flash = {
		.function = ROBOTCAR_FUNC_RESET_FLASH,
		.payload_len = 1,
		.payload = {ROBOTCAR_SAVE_VERIFY},
	};
	const struct robotcar_frame test_mode = {
		.function = ROBOTCAR_FUNC_TEST_MODE,
		.payload_len = 2,
		.payload = {1, ROBOTCAR_SAVE_VERIFY},
	};
	const struct robotcar_frame clear_yaw = {
		.function = ROBOTCAR_FUNC_TEST_CLEAR_YAW,
		.payload_len = 1,
		.payload = {1},
	};

	setup_service(&service, &fake);
	zassert_equal(robotcar_command_service_handle_frame(&service, &reset_flash),
		      ROBOTCAR_COMMAND_OK);
	zassert_true(fake.reset_flash);
	zassert_equal(service.settings.car_type, ROBOTCAR_CAR_SUNRISE);
	zassert_equal(robotcar_command_service_handle_frame(&service, &test_mode),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(fake.test_mode, 1);
	zassert_equal(robotcar_command_service_handle_frame(&service, &clear_yaw),
		      ROBOTCAR_COMMAND_OK);
	zassert_true(fake.clear_yaw);
}

ZTEST(command_service, test_bus_servo_command_builds_uart_packet)
{
	struct robotcar_command_service service;
	struct fake_io fake;
	const struct robotcar_frame frame = {
		.function = ROBOTCAR_FUNC_UART_SERVO,
		.payload_len = 5,
		.payload = {1, 0xd0, 0x07, 0x64, 0x00},
	};

	setup_service(&service, &fake);
	zassert_equal(robotcar_command_service_handle_frame(&service, &frame),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(fake.bus_len, ROBOTCAR_BUS_SERVO_MOVE_PACKET_SIZE);
	zassert_equal(fake.bus_packet[0], 0xff);
	zassert_equal(fake.bus_packet[2], 1);
	zassert_equal(fake.bus_packet[6], 0x07);
	zassert_equal(fake.bus_packet[7], 0xd0);
}

ZTEST_SUITE(command_service, NULL, NULL, NULL, NULL, NULL);
