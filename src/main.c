#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/printk.h>

#include "robotcar/command_service.h"
#include "robotcar/protocol.h"
#include "robotcar/report_service.h"
#include "robotcar_settings_storage.h"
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
K_MSGQ_DEFINE(host_uart_rx_queue, sizeof(uint8_t), 128, 1);

static void host_uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	while (true) {
		uart_irq_update(dev);
		if (!uart_irq_rx_ready(dev)) {
			break;
		}
		uint8_t buffer[16];
		const int len = uart_fifo_read(dev, buffer, sizeof(buffer));

		for (int i = 0; i < len; i++) {
			(void)k_msgq_put(&host_uart_rx_queue, &buffer[i], K_NO_WAIT);
		}
	}
}

static void init_host_uart_rx(void)
{
	if ((host_uart == NULL) || !device_is_ready(host_uart)) {
		return;
	}

	(void)uart_irq_callback_user_data_set(host_uart, host_uart_isr, NULL);
	uart_irq_rx_enable(host_uart);
}

static void process_host_uart(void)
{
	if ((host_uart == NULL) || !device_is_ready(host_uart)) {
		return;
	}

	uint8_t byte;
	struct robotcar_frame frame;

	while (k_msgq_get(&host_uart_rx_queue, &byte, K_NO_WAIT) == 0) {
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
	struct robotcar_settings initial_settings;

	(void)robotcar_zephyr_settings_load(&initial_settings);
	robotcar_zephyr_io_init(&io, &initial_settings);
	robotcar_zephyr_report_io_init(&report_io);
	robotcar_command_service_init(&command_service, &initial_settings, &io);
	robotcar_report_service_init(&report_service, &report_io, true);
	robotcar_protocol_parser_init(&host_parser, ROBOTCAR_PTO_DEVICE_ID);
	init_host_uart_rx();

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
			robotcar_zephyr_io_tick_10ms(&command_service.settings);
		}
		k_sleep(K_MSEC(1));
	}
}
