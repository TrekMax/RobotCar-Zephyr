#include "robotcar_oled.h"

#include <errno.h>
#include <stdio.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/display/cfb.h>
#include <zephyr/drivers/display.h>

#include "robotcar/oled.h"

#define OLED_LINE_HEIGHT 8
#define OLED_LINE_LEN 32

#define OLED_NODE DT_CHOSEN(zephyr_display)

#if DT_NODE_HAS_STATUS(OLED_NODE, okay)
static const struct device *const oled_display = DEVICE_DT_GET(OLED_NODE);
#else
static const struct device *const oled_display;
#endif

static int draw_lines(const char *line0, const char *line1, const char *line2,
		      const char *line3)
{
	int ret;

	if (oled_display == NULL) {
		return -ENODEV;
	}

	ret = cfb_framebuffer_clear(oled_display, false);
	if (ret < 0) {
		return ret;
	}

	if (line0 != NULL) {
		ret = cfb_print(oled_display, line0, 0, 0 * OLED_LINE_HEIGHT);
		if (ret < 0) {
			return ret;
		}
	}
	if (line1 != NULL) {
		ret = cfb_print(oled_display, line1, 0, 1 * OLED_LINE_HEIGHT);
		if (ret < 0) {
			return ret;
		}
	}
	if (line2 != NULL) {
		ret = cfb_print(oled_display, line2, 0, 2 * OLED_LINE_HEIGHT);
		if (ret < 0) {
			return ret;
		}
	}
	if (line3 != NULL) {
		ret = cfb_print(oled_display, line3, 0, 3 * OLED_LINE_HEIGHT);
		if (ret < 0) {
			return ret;
		}
	}

	return cfb_framebuffer_finalize(oled_display);
}

int robotcar_zephyr_oled_init(void)
{
	int ret;

	if (oled_display == NULL) {
		return -ENODEV;
	}
	if (!device_is_ready(oled_display)) {
		return -ENODEV;
	}

	ret = display_set_pixel_format(oled_display, PIXEL_FORMAT_MONO10);
	if (ret < 0) {
		ret = display_set_pixel_format(oled_display, PIXEL_FORMAT_MONO01);
		if (ret < 0) {
			return ret;
		}
	}

	ret = cfb_framebuffer_init(oled_display);
	if (ret < 0) {
		return ret;
	}

	(void)cfb_framebuffer_set_font(oled_display, 0);
	(void)cfb_set_kerning(oled_display, 0);

	ret = cfb_framebuffer_clear(oled_display, true);
	if (ret < 0) {
		return ret;
	}

	ret = display_blanking_off(oled_display);
	if ((ret < 0) && (ret != -ENOSYS)) {
		return ret;
	}

	return 0;
}

int robotcar_zephyr_oled_clear(void)
{
	if (oled_display == NULL) {
		return -ENODEV;
	}

	return cfb_framebuffer_clear(oled_display, true);
}

int robotcar_zephyr_oled_show_boot(uint8_t car_type, uint8_t major,
				   uint8_t minor)
{
	char line1[OLED_LINE_LEN];
	char line2[OLED_LINE_LEN];

	(void)snprintf(line1, sizeof(line1), "FW V%u.%u", major, minor);
	(void)snprintf(line2, sizeof(line2), "Car type %u", car_type);

	return draw_lines("RobotCar Zephyr", line1, line2, "OLED ready");
}

static int show_imu_page(const struct robotcar_report_snapshot *snapshot)
{
	char line1[OLED_LINE_LEN];
	char line2[OLED_LINE_LEN];
	char line3[OLED_LINE_LEN];
	const int16_t roll = snapshot != NULL ? snapshot->attitude.roll_z10000 : 0;
	const int16_t pitch = snapshot != NULL ? snapshot->attitude.pitch_z10000 : 0;
	const int16_t yaw = snapshot != NULL ? snapshot->attitude.yaw_z10000 : 0;

	(void)snprintf(line1, sizeof(line1), "Roll %d", roll);
	(void)snprintf(line2, sizeof(line2), "Pitch %d", pitch);
	(void)snprintf(line3, sizeof(line3), "Yaw %d", yaw);

	return draw_lines("IMU attitude", line1, line2, line3);
}

static int show_voltage_page(const struct robotcar_report_snapshot *snapshot)
{
	char line1[OLED_LINE_LEN];
	char line2[OLED_LINE_LEN];
	const uint8_t voltage_z10 =
		snapshot != NULL ? snapshot->speed.voltage_z10 : 0u;

	(void)snprintf(line1, sizeof(line1), "Voltage %u.%uV",
		       voltage_z10 / 10u, voltage_z10 % 10u);
	(void)snprintf(line2, sizeof(line2), "Speed %d %d %d",
		       snapshot != NULL ? snapshot->speed.vx : 0,
		       snapshot != NULL ? snapshot->speed.vy : 0,
		       snapshot != NULL ? snapshot->speed.vz : 0);

	return draw_lines("Power", line1, line2, NULL);
}

static int show_motor_page(const int16_t motor_pwm[4])
{
	char line1[OLED_LINE_LEN];
	char line2[OLED_LINE_LEN];

	(void)snprintf(line1, sizeof(line1), "M1 %d M2 %d",
		       motor_pwm != NULL ? motor_pwm[0] : 0,
		       motor_pwm != NULL ? motor_pwm[1] : 0);
	(void)snprintf(line2, sizeof(line2), "M3 %d M4 %d",
		       motor_pwm != NULL ? motor_pwm[2] : 0,
		       motor_pwm != NULL ? motor_pwm[3] : 0);

	return draw_lines("Motor PWM", line1, line2, NULL);
}

static int show_servo_page(uint8_t test_mode)
{
	char line1[OLED_LINE_LEN];

	(void)snprintf(line1, sizeof(line1), "Test mode %u", test_mode);

	return draw_lines("UART servo", line1, "No feedback", NULL);
}

int robotcar_zephyr_oled_show_page(
	uint8_t flag, const struct robotcar_report_snapshot *snapshot,
	const int16_t motor_pwm[4], uint8_t test_mode)
{
	switch (flag) {
	case ROBOTCAR_OLED_FLAG_NO_DISPLAY:
		return robotcar_zephyr_oled_clear();
	case ROBOTCAR_OLED_FLAG_IMU:
		return show_imu_page(snapshot);
	case ROBOTCAR_OLED_FLAG_VOLTAGE:
		return show_voltage_page(snapshot);
	case ROBOTCAR_OLED_FLAG_MOTOR_SPEED:
		return show_motor_page(motor_pwm);
	case ROBOTCAR_OLED_FLAG_UART_SERVO:
		return show_servo_page(test_mode);
	default:
		return -EINVAL;
	}
}
