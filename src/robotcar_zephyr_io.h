#ifndef ROBOTCAR_ZEPHYR_IO_H
#define ROBOTCAR_ZEPHYR_IO_H

#include "robotcar/command_service.h"
#include "robotcar/report_service.h"
#include "robotcar/settings.h"

void robotcar_zephyr_io_init(struct robotcar_command_io *io, const struct robotcar_settings *initial_settings);
void robotcar_zephyr_report_io_init(struct robotcar_report_io *io);
bool robotcar_zephyr_io_auto_report_enabled(void);
void robotcar_zephyr_io_notify_can_rx(void);
void robotcar_zephyr_io_tick_10ms(const struct robotcar_settings *settings);

#endif
