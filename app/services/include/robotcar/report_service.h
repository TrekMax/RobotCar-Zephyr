#ifndef ROBOTCAR_REPORT_SERVICE_H
#define ROBOTCAR_REPORT_SERVICE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "robotcar/report_packet.h"

#define ROBOTCAR_REPORT_WINDOW_TICKS 40u

enum robotcar_report_imu_type {
	ROBOTCAR_REPORT_IMU_NONE = 0,
	ROBOTCAR_REPORT_IMU_MPU9250,
	ROBOTCAR_REPORT_IMU_ICM20948,
};

struct robotcar_report_snapshot {
	struct robotcar_report_speed speed;
	int32_t encoder[4];
	enum robotcar_report_imu_type imu_type;
	struct robotcar_report_imu_raw imu_raw;
	struct robotcar_report_attitude attitude;
};

struct robotcar_report_io {
	void *user;
	int (*get_snapshot)(void *user, struct robotcar_report_snapshot *snapshot);
	int (*send_packet)(void *user, const uint8_t *packet, size_t len);
};

struct robotcar_report_service {
	bool enabled;
	uint8_t tick_count;
	struct robotcar_report_io io;
};

void robotcar_report_service_init(struct robotcar_report_service *service,
				  const struct robotcar_report_io *io,
				  bool enabled);
void robotcar_report_service_set_enabled(struct robotcar_report_service *service,
					 bool enabled);
int robotcar_report_service_tick(struct robotcar_report_service *service);

#endif
