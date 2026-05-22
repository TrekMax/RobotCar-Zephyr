#include "robotcar_zephyr_io.h"

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#if DT_NODE_HAS_STATUS(DT_ALIAS(host_uart), okay)
#define HOST_UART_NODE DT_ALIAS(host_uart)
static const struct device *const host_uart = DEVICE_DT_GET(HOST_UART_NODE);
#else
static const struct device *const host_uart;
#endif

#if DT_NODE_HAS_STATUS(DT_ALIAS(servo_uart), okay)
#define SERVO_UART_NODE DT_ALIAS(servo_uart)
static const struct device *const servo_uart = DEVICE_DT_GET(SERVO_UART_NODE);
#else
static const struct device *const servo_uart;
#endif

struct robotcar_zephyr_io_state {
	bool auto_report;
	struct robotcar_report_snapshot report_snapshot;
};

static struct robotcar_zephyr_io_state io_state = {
	.auto_report = true,
};

static void set_auto_report(void *user, bool enabled)
{
	struct robotcar_zephyr_io_state *state = user;

	state->auto_report = enabled;
}

static void set_beep(void *user, uint16_t duration_ms)
{
	ARG_UNUSED(user);
	printk("beep %u ms\n", duration_ms);
}

static void set_motor_pwm(void *user, const int16_t pwm[4])
{
	ARG_UNUSED(user);
	printk("motor pwm %d %d %d %d\n", pwm[0], pwm[1], pwm[2], pwm[3]);
}

static void set_motion(void *user, struct robotcar_motion_command command,
		       bool yaw_adjust)
{
	struct robotcar_zephyr_io_state *state = user;

	state->report_snapshot.speed.vx = command.vx;
	state->report_snapshot.speed.vy = command.vy;
	state->report_snapshot.speed.vz = command.vz;
	ARG_UNUSED(yaw_adjust);
	printk("motion vx=%d vy=%d vz=%d yaw=%d\n", command.vx, command.vy,
	       command.vz, yaw_adjust ? 1 : 0);
}

static int send_bus_servo(void *user, const uint8_t *data, size_t len)
{
	ARG_UNUSED(user);

	if ((data == NULL) || (servo_uart == NULL) || !device_is_ready(servo_uart)) {
		return -1;
	}
	for (size_t i = 0; i < len; i++) {
		uart_poll_out(servo_uart, data[i]);
	}
	return 0;
}

static void save_settings(void *user, const struct robotcar_settings *settings)
{
	ARG_UNUSED(user);
	ARG_UNUSED(settings);
	printk("settings save requested\n");
}

static int get_report_snapshot(void *user,
			       struct robotcar_report_snapshot *snapshot)
{
	struct robotcar_zephyr_io_state *state = user;

	if (snapshot == NULL) {
		return -1;
	}

	*snapshot = state->report_snapshot;
	return 0;
}

static int send_report_packet(void *user, const uint8_t *packet, size_t len)
{
	ARG_UNUSED(user);

	if ((packet == NULL) || (host_uart == NULL) || !device_is_ready(host_uart)) {
		return -1;
	}
	for (size_t i = 0; i < len; i++) {
		uart_poll_out(host_uart, packet[i]);
	}
	return 0;
}

void robotcar_zephyr_io_init(struct robotcar_command_io *io)
{
	if (io == NULL) {
		return;
	}

	*io = (struct robotcar_command_io){
		.user = &io_state,
		.set_auto_report = set_auto_report,
		.set_beep = set_beep,
		.set_motor_pwm = set_motor_pwm,
		.set_motion = set_motion,
		.send_bus_servo = send_bus_servo,
		.save_settings = save_settings,
	};
}

void robotcar_zephyr_report_io_init(struct robotcar_report_io *io)
{
	if (io == NULL) {
		return;
	}

	*io = (struct robotcar_report_io){
		.user = &io_state,
		.get_snapshot = get_report_snapshot,
		.send_packet = send_report_packet,
	};
}

bool robotcar_zephyr_io_auto_report_enabled(void)
{
	return io_state.auto_report;
}
