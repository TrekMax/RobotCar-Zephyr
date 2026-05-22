#include "robotcar/report_service.h"

void robotcar_report_service_init(struct robotcar_report_service *service,
				  const struct robotcar_report_io *io,
				  bool enabled)
{
	(void)service;
	(void)io;
	(void)enabled;
}

void robotcar_report_service_set_enabled(struct robotcar_report_service *service,
					 bool enabled)
{
	(void)service;
	(void)enabled;
}

int robotcar_report_service_tick(struct robotcar_report_service *service)
{
	(void)service;
	return -1;
}
