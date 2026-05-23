#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/printk.h>

#include "robotcar/command_service.h"
#include "robotcar/protocol.h"
#include "robotcar/report_service.h"
#include "robotcar/sbus.h"
#include "robotcar_settings_storage.h"
#include "robotcar_zephyr_io.h"

#if DT_NODE_HAS_STATUS(DT_ALIAS(host_uart), okay)
#define HOST_UART_NODE DT_ALIAS(host_uart)
static const struct device *const host_uart = DEVICE_DT_GET(HOST_UART_NODE);
#else
static const struct device *const host_uart;
#endif

#if DT_NODE_HAS_STATUS(DT_ALIAS(sbus_uart), okay)
#define SBUS_UART_NODE DT_ALIAS(sbus_uart)
static const struct device *const sbus_uart = DEVICE_DT_GET(SBUS_UART_NODE);
#else
static const struct device *const sbus_uart;
#endif

#if DT_HAS_CHOSEN(zephyr_canbus)
static const struct device *const can_dev =
	DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));
#else
static const struct device *const can_dev;
#endif

static struct robotcar_command_service command_service;
static struct robotcar_report_service report_service;
static struct robotcar_protocol_parser host_parser;
static struct robotcar_sbus_parser sbus_parser;
K_MSGQ_DEFINE(host_uart_rx_queue, sizeof(uint8_t), 128, 1);
K_MSGQ_DEFINE(sbus_uart_rx_queue, sizeof(uint8_t), 128, 1);
K_MSGQ_DEFINE(can_rx_queue, sizeof(struct can_frame), 16, 4);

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

static void sbus_uart_isr(const struct device *dev, void *user_data)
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
			(void)k_msgq_put(&sbus_uart_rx_queue, &buffer[i], K_NO_WAIT);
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

static void init_sbus_uart_rx(void)
{
	if ((sbus_uart == NULL) || !device_is_ready(sbus_uart)) {
		return;
	}

	(void)uart_irq_callback_user_data_set(sbus_uart, sbus_uart_isr, NULL);
	uart_irq_rx_enable(sbus_uart);
}

static void init_can_rx(void)
{
	static const struct can_filter filter = {
		.id = ROBOTCAR_CAN_STANDARD_ID,
		.mask = CAN_STD_ID_MASK,
	};

	if ((can_dev == NULL) || !device_is_ready(can_dev)) {
		return;
	}

	if (can_add_rx_filter_msgq(can_dev, &can_rx_queue, &filter) < 0) {
		return;
	}
	(void)can_start(can_dev);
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

static void write_le_i16(uint8_t *out, int16_t value)
{
	const uint16_t raw = (uint16_t)value;

	out[0] = (uint8_t)(raw & 0xffu);
	out[1] = (uint8_t)(raw >> 8);
}

static void dispatch_sbus_motion(struct robotcar_motion_command command)
{
	struct robotcar_frame motion_frame = {
		.device_id = ROBOTCAR_PTO_DEVICE_ID,
		.function = ROBOTCAR_FUNC_MOTION,
		.payload_len = 7u,
	};

	motion_frame.payload[0] = 0u;
	write_le_i16(&motion_frame.payload[1], command.vx);
	write_le_i16(&motion_frame.payload[3], command.vy);
	write_le_i16(&motion_frame.payload[5], command.vz);
	(void)robotcar_command_service_handle_frame(&command_service, &motion_frame);
}

static void process_sbus_uart(void)
{
	if ((sbus_uart == NULL) || !device_is_ready(sbus_uart)) {
		return;
	}

	uint8_t byte;
	struct robotcar_sbus_frame sbus_frame;
	struct robotcar_motion_command command;

	while (k_msgq_get(&sbus_uart_rx_queue, &byte, K_NO_WAIT) == 0) {
		const enum robotcar_sbus_result result =
			robotcar_sbus_parse_byte(&sbus_parser, byte, &sbus_frame);

		if (result != ROBOTCAR_SBUS_FRAME_READY) {
			continue;
		}
		if (robotcar_sbus_to_motion(command_service.settings.car_type,
					    &sbus_frame, &command) == 0) {
			dispatch_sbus_motion(command);
		} else {
			dispatch_sbus_motion((struct robotcar_motion_command){ 0 });
		}
	}
}

static void process_can_frames(void)
{
	if ((can_dev == NULL) || !device_is_ready(can_dev)) {
		return;
	}

	struct can_frame frame;
	struct robotcar_frame command;

	while (k_msgq_get(&can_rx_queue, &frame, K_NO_WAIT) == 0) {
		robotcar_zephyr_io_notify_can_rx();
		if ((frame.dlc != ROBOTCAR_CAN_DLC) ||
		    ((frame.flags & CAN_FRAME_IDE) != 0u)) {
			continue;
		}
		if (robotcar_protocol_parse_can(frame.data, &command)) {
			(void)robotcar_command_service_handle_frame(&command_service, &command);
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
	robotcar_sbus_parser_init(&sbus_parser);
	init_host_uart_rx();
	init_sbus_uart_rx();
	init_can_rx();

	printk("RobotCar Zephyr firmware started\n");
	uint8_t ten_ms_divider = 0u;

	while (true) {
		process_host_uart();
		process_sbus_uart();
		process_can_frames();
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
