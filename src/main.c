#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/printk.h>

#include "robotcar/command_service.h"
#include "robotcar/protocol.h"
#include "robotcar_zephyr_io.h"

#if DT_NODE_HAS_STATUS(DT_ALIAS(host_uart), okay)
#define HOST_UART_NODE DT_ALIAS(host_uart)
static const struct device *const host_uart = DEVICE_DT_GET(HOST_UART_NODE);
#else
static const struct device *const host_uart;
#endif

static struct robotcar_command_service command_service;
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

	robotcar_zephyr_io_init(&io);
	robotcar_command_service_init(&command_service, NULL, &io);
	robotcar_protocol_parser_init(&host_parser, ROBOTCAR_PTO_DEVICE_ID);

	printk("RobotCar Zephyr firmware started\n");
	while (true) {
		process_host_uart();
		k_sleep(K_MSEC(1));
	}
}
