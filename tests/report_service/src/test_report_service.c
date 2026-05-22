#include <string.h>

#include <zephyr/ztest.h>

#include "robotcar/protocol.h"
#include "robotcar/report_service.h"

struct fake_report_io {
	struct robotcar_report_snapshot snapshot;
	int snapshot_status;
	uint8_t sent_function[8];
	size_t sent_count;
	size_t snapshot_count;
};

static int fake_get_snapshot(void *user, struct robotcar_report_snapshot *snapshot)
{
	struct fake_report_io *fake = user;

	fake->snapshot_count++;
	if (fake->snapshot_status != 0) {
		return fake->snapshot_status;
	}
	*snapshot = fake->snapshot;
	return 0;
}

static int fake_send_packet(void *user, const uint8_t *packet, size_t len)
{
	struct fake_report_io *fake = user;

	zassert_true(len >= 5);
	zassert_equal(packet[0], ROBOTCAR_PTO_HEAD);
	zassert_equal(packet[1], ROBOTCAR_PTO_REPLY_ID);
	fake->sent_function[fake->sent_count++] = packet[3];
	return 0;
}

static void setup_service(struct robotcar_report_service *service,
			  struct fake_report_io *fake, bool enabled)
{
	const struct robotcar_report_io io = {
		.user = fake,
		.get_snapshot = fake_get_snapshot,
		.send_packet = fake_send_packet,
	};

	memset(fake, 0, sizeof(*fake));
	fake->snapshot = (struct robotcar_report_snapshot){
		.speed = { .vx = 1, .vy = 2, .vz = 3, .voltage_z10 = 120 },
		.encoder = { 1, 2, 3, 4 },
		.imu_type = ROBOTCAR_REPORT_IMU_ICM20948,
		.imu_raw = {
			.gyro = { 1, 2, 3 },
			.accel = { 4, 5, 6 },
			.compass = { 7, 8, 9 },
		},
		.attitude = {
			.roll_z10000 = 10,
			.pitch_z10000 = 20,
			.yaw_z10000 = 30,
		},
	};
	robotcar_report_service_init(service, &io, enabled);
}

ZTEST(report_service, test_tick_sends_legacy_40ms_report_sequence)
{
	struct robotcar_report_service service;
	struct fake_report_io fake;

	setup_service(&service, &fake, true);

	for (size_t i = 0; i < 32; i++) {
		(void)robotcar_report_service_tick(&service);
	}

	zassert_equal(fake.sent_count, 4);
	zassert_equal(fake.sent_function[0], ROBOTCAR_FUNC_REPORT_SPEED);
	zassert_equal(fake.sent_function[1], ROBOTCAR_FUNC_REPORT_ICM_RAW);
	zassert_equal(fake.sent_function[2], ROBOTCAR_FUNC_REPORT_IMU_ATT);
	zassert_equal(fake.sent_function[3], ROBOTCAR_FUNC_REPORT_ENCODER);
	zassert_equal(fake.snapshot_count, 4);
}

ZTEST(report_service, test_disabled_service_advances_without_snapshot_or_send)
{
	struct robotcar_report_service service;
	struct fake_report_io fake;

	setup_service(&service, &fake, false);

	for (size_t i = 0; i < 45; i++) {
		zassert_equal(robotcar_report_service_tick(&service), 0);
	}

	zassert_equal(fake.sent_count, 0);
	zassert_equal(fake.snapshot_count, 0);
}

ZTEST(report_service, test_window_wraps_and_sends_speed_again)
{
	struct robotcar_report_service service;
	struct fake_report_io fake;

	setup_service(&service, &fake, true);

	for (size_t i = 0; i < 43; i++) {
		(void)robotcar_report_service_tick(&service);
	}

	zassert_equal(fake.sent_count, 5);
	zassert_equal(fake.sent_function[0], ROBOTCAR_FUNC_REPORT_SPEED);
	zassert_equal(fake.sent_function[4], ROBOTCAR_FUNC_REPORT_SPEED);
}

ZTEST(report_service, test_imu_none_skips_raw_and_attitude_slots)
{
	struct robotcar_report_service service;
	struct fake_report_io fake;

	setup_service(&service, &fake, true);
	fake.snapshot.imu_type = ROBOTCAR_REPORT_IMU_NONE;

	for (size_t i = 0; i < 32; i++) {
		(void)robotcar_report_service_tick(&service);
	}

	zassert_equal(fake.sent_count, 2);
	zassert_equal(fake.sent_function[0], ROBOTCAR_FUNC_REPORT_SPEED);
	zassert_equal(fake.sent_function[1], ROBOTCAR_FUNC_REPORT_ENCODER);
	zassert_equal(fake.snapshot_count, 4);
}

ZTEST(report_service, test_snapshot_failure_is_reported_without_send)
{
	struct robotcar_report_service service;
	struct fake_report_io fake;

	setup_service(&service, &fake, true);
	fake.snapshot_status = -7;

	for (size_t i = 0; i < 2; i++) {
		(void)robotcar_report_service_tick(&service);
	}

	zassert_equal(fake.sent_count, 0);
	zassert_equal(fake.snapshot_count, 1);
}

ZTEST(report_service, test_invalid_arguments_are_rejected)
{
	struct robotcar_report_service service;

	robotcar_report_service_init(NULL, NULL, true);
	robotcar_report_service_set_enabled(NULL, true);
	zassert_equal(robotcar_report_service_tick(NULL), -1);

	robotcar_report_service_init(&service, NULL, true);
	zassert_equal(robotcar_report_service_tick(&service), -1);
}

ZTEST_SUITE(report_service, NULL, NULL, NULL, NULL, NULL);
