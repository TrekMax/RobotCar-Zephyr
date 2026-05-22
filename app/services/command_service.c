#include "robotcar/command_service.h"

void robotcar_command_service_init(struct robotcar_command_service *service,
				   const struct robotcar_settings *settings,
				   const struct robotcar_command_io *io)
{
	(void)service;
	(void)settings;
	(void)io;
}

enum robotcar_command_status robotcar_command_service_handle_frame(
	struct robotcar_command_service *service, const struct robotcar_frame *frame)
{
	(void)service;
	(void)frame;
	return ROBOTCAR_COMMAND_UNSUPPORTED;
}
