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

static void fake_motion(void *user, struct robotcar_motion_command command,
			bool yaw_adjust)
{
	((struct fake_io *)user)->motion = command;
	((struct fake_io *)user)->yaw_adjust = yaw_adjust;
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
		.set_motor_pwm = fake_pwm,
		.set_motion = fake_motion,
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
	zassert_equal(robotcar_command_service_handle_frame(&service, &frame),
		      ROBOTCAR_COMMAND_OK);
	zassert_equal(fake.pwm[0], 2000);
	zassert_equal(fake.pwm[1], -2000);
	zassert_equal(fake.pwm[2], 1000);
	zassert_equal(fake.pwm[3], -1000);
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
