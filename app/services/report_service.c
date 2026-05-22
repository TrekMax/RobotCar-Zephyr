#include "robotcar/report_service.h"

#include "robotcar/protocol.h"

static int send_scheduled_packet(struct robotcar_report_service *service,
				 const struct robotcar_report_snapshot *snapshot)
{
	uint8_t packet[ROBOTCAR_PROTOCOL_MAX_PAYLOAD + 5u];
	int len = 0;

	switch (service->tick_count) {
	case 1u:
		len = robotcar_report_pack_speed(&snapshot->speed, packet, sizeof(packet));
		break;
	case 11u:
		if (snapshot->imu_type == ROBOTCAR_REPORT_IMU_NONE) {
			return 0;
		}
		len = robotcar_report_pack_imu_raw(
			snapshot->imu_type == ROBOTCAR_REPORT_IMU_ICM20948 ?
				ROBOTCAR_FUNC_REPORT_ICM_RAW :
				ROBOTCAR_FUNC_REPORT_MPU_RAW,
			&snapshot->imu_raw, packet, sizeof(packet));
		break;
	case 21u:
		if (snapshot->imu_type == ROBOTCAR_REPORT_IMU_NONE) {
			return 0;
		}
		len = robotcar_report_pack_attitude(&snapshot->attitude, packet,
						    sizeof(packet));
		break;
	case 31u:
		len = robotcar_report_pack_encoder(snapshot->encoder, packet,
						   sizeof(packet));
		break;
	default:
		return 0;
	}

	if ((len < 0) || (service->io.send_packet == NULL)) {
		return -1;
	}

	return service->io.send_packet(service->io.user, packet, (size_t)len);
}

static void advance_tick(struct robotcar_report_service *service)
{
	service->tick_count++;
	if (service->tick_count > ROBOTCAR_REPORT_WINDOW_TICKS) {
		service->tick_count = 0u;
	}
}

void robotcar_report_service_init(struct robotcar_report_service *service,
				  const struct robotcar_report_io *io,
				  bool enabled)
{
	if (service == NULL) {
		return;
	}

	*service = (struct robotcar_report_service){
		.enabled = enabled,
	};
	if (io != NULL) {
		service->io = *io;
	}
}

void robotcar_report_service_set_enabled(struct robotcar_report_service *service,
					 bool enabled)
{
	if (service == NULL) {
		return;
	}

	service->enabled = enabled;
}

int robotcar_report_service_tick(struct robotcar_report_service *service)
{
	struct robotcar_report_snapshot snapshot;
	int status = 0;

	if (service == NULL) {
		return -1;
	}
	if (service->enabled &&
	    ((service->io.get_snapshot == NULL) || (service->io.send_packet == NULL))) {
		return -1;
	}

	if (service->enabled &&
	    ((service->tick_count == 1u) || (service->tick_count == 11u) ||
	     (service->tick_count == 21u) || (service->tick_count == 31u))) {
		if (service->io.get_snapshot == NULL) {
			status = -1;
		} else {
			status = service->io.get_snapshot(service->io.user, &snapshot);
			if (status == 0) {
				status = send_scheduled_packet(service, &snapshot);
			}
		}
	}

	advance_tick(service);
	return status;
}
