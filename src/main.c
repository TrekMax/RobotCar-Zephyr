#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/printk.h>

#include "robotcar/command_service.h"
#include "robotcar/protocol.h"
#include "robotcar/report_service.h"
#include "robotcar_zephyr_io.h"

#if DT_NODE_HAS_STATUS(DT_ALIAS(host_uart), okay)
#define HOST_UART_NODE DT_ALIAS(host_uart)
static const struct device *const host_uart = DEVICE_DT_GET(HOST_UART_NODE);
#else
static const struct device *const host_uart;
#endif

static struct robotcar_command_service command_service;
static struct robotcar_report_service report_service;
static struct robotcar_protocol_parser host_parser;

static void process_host_uart(void)
{
	if ((host_uart == NULL) || !device_is_ready(host_uart)) {
		return;
	}

	uint8_t byte;
	struct robotcar_frame frame;

	while (uart_poll_in(host_uart, &byte) == 0) {
		const enum robotcar_protocol_result result =
			robotcar_protocol_parse_byte(&host_parser, byte, &frame);

		if (result == ROBOTCAR_PROTOCOL_FRAME_READY) {
			(void)robotcar_command_service_handle_frame(&command_service,
								    &frame);
		}
	}
}

int main(void)
{
	struct robotcar_command_io io;
	struct robotcar_report_io report_io;

	robotcar_zephyr_io_init(&io);
	robotcar_zephyr_report_io_init(&report_io);
	robotcar_command_service_init(&command_service, NULL, &io);
	robotcar_report_service_init(&report_service, &report_io, true);
	robotcar_protocol_parser_init(&host_parser, ROBOTCAR_PTO_DEVICE_ID);

	printk("RobotCar Zephyr firmware started\n");
	uint8_t ten_ms_divider = 0u;

	while (true) {
		process_host_uart();
		robotcar_report_service_set_enabled(
			&report_service, robotcar_zephyr_io_auto_report_enabled());
		(void)robotcar_report_service_tick(&report_service);
		ten_ms_divider++;
		if (ten_ms_divider >= 10u) {
			ten_ms_divider = 0u;
			robotcar_zephyr_io_tick_10ms();
		}
		k_sleep(K_MSEC(1));
	}
}
