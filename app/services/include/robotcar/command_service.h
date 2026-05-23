#ifndef ROBOTCAR_COMMAND_SERVICE_H
#define ROBOTCAR_COMMAND_SERVICE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "robotcar/protocol.h"
#include "robotcar/settings.h"

#define ROBOTCAR_MOTOR_MAX_PULSE 3600
#define ROBOTCAR_MOTOR_IGNORE_PULSE 1600
#define ROBOTCAR_MOTOR_SUNRISE_IGNORE_PULSE 2000

enum robotcar_command_status {
	ROBOTCAR_COMMAND_OK = 0,
	ROBOTCAR_COMMAND_BAD_PAYLOAD = -1,
	ROBOTCAR_COMMAND_UNSUPPORTED = -2,
	ROBOTCAR_COMMAND_IO_ERROR = -3,
};

struct robotcar_command_io {
	void *user;
	void (*set_auto_report)(void *user, bool enabled);
	void (*set_beep)(void *user, uint16_t duration_ms);
	void (*set_pwm_servo)(void *user, uint8_t index, uint8_t angle);
	void (*set_pwm_servo_all)(void *user, const uint8_t angles[4]);
	void (*set_rgb)(void *user, uint8_t index, uint8_t red, uint8_t green,
			uint8_t blue);
	void (*set_rgb_effect)(void *user, uint8_t effect, uint8_t speed,
			       uint8_t color);
	void (*set_motor_pwm)(void *user, const int16_t pwm[4]);
	void (*set_motion)(void *user, struct robotcar_motion_command command,
			   bool yaw_adjust);
	void (*set_car_run)(void *user, uint8_t state, uint16_t speed,
			    bool yaw_adjust);
	void (*reset_state)(void *user);
	void (*request_data)(void *user, uint8_t request, uint8_t param,
			     const struct robotcar_settings *settings);
	void (*set_can_rx_beep)(void *user, bool enabled);
	void (*set_oled_flag)(void *user, uint8_t flag);
	void (*reset_flash)(void *user);
	void (*set_test_mode)(void *user, uint8_t mode);
	void (*clear_yaw)(void *user);
	void (*set_ackerman_default_angle)(void *user, uint8_t angle);
	void (*set_ackerman_steering)(void *user, int8_t angle, bool with_car);
	int (*send_bus_servo)(void *user, const uint8_t *data, size_t len);
	void (*save_settings)(void *user, const struct robotcar_settings *settings);
};

struct robotcar_command_service {
	struct robotcar_settings settings;
	struct robotcar_command_io io;
};

void robotcar_command_service_init(struct robotcar_command_service *service,
				   const struct robotcar_settings *settings,
				   const struct robotcar_command_io *io);
enum robotcar_command_status robotcar_command_service_handle_frame(
	struct robotcar_command_service *service, const struct robotcar_frame *frame);

#endif
