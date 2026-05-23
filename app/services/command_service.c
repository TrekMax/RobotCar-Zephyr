#include "robotcar/command_service.h"

#include <string.h>

#include "robotcar/bus_servo.h"
#include "robotcar/pwm_servo.h"

static uint16_t read_le16(const uint8_t *data)
{
	return ((uint16_t)data[1] << 8) | data[0];
}

static int16_t read_le_i16(const uint8_t *data)
{
	return (int16_t)read_le16(data);
}

static void save_if_requested(struct robotcar_command_service *service, uint8_t verify)
{
	if ((verify == ROBOTCAR_SAVE_VERIFY) && (service->io.save_settings != NULL)) {
		service->io.save_settings(service->io.user, &service->settings);
	}
}

static enum robotcar_command_status send_bus_packet(
	struct robotcar_command_service *service, const uint8_t *data, size_t len)
{
	if (service->io.send_bus_servo == NULL) {
		return ROBOTCAR_COMMAND_OK;
	}
	if (service->io.send_bus_servo(service->io.user, data, len) != 0) {
		return ROBOTCAR_COMMAND_IO_ERROR;
	}
	return ROBOTCAR_COMMAND_OK;
}

static int16_t motor_percent_to_pwm(enum robotcar_car_type car_type, int8_t percent)
{
	if (percent == 0) {
		return 0;
	}

	int16_t magnitude = percent < 0 ? -(int16_t)percent : (int16_t)percent;

	if (magnitude > 100) {
		magnitude = 100;
	}

	const int16_t ignore =
		(car_type == ROBOTCAR_CAR_SUNRISE) ?
			ROBOTCAR_MOTOR_SUNRISE_IGNORE_PULSE :
			ROBOTCAR_MOTOR_IGNORE_PULSE;
	const int16_t span = ROBOTCAR_MOTOR_MAX_PULSE - ignore;
	int16_t pwm = ignore + (int16_t)(magnitude * span / 100);

	if (pwm > ROBOTCAR_MOTOR_MAX_PULSE) {
		pwm = ROBOTCAR_MOTOR_MAX_PULSE;
	}

	return percent < 0 ? -pwm : pwm;
}

void robotcar_command_service_init(struct robotcar_command_service *service,
				   const struct robotcar_settings *settings,
				   const struct robotcar_command_io *io)
{
	if (service == NULL) {
		return;
	}

	if (settings != NULL) {
		service->settings = *settings;
		robotcar_settings_sanitize(&service->settings);
	} else {
		robotcar_settings_defaults(&service->settings);
	}
	if (io != NULL) {
		service->io = *io;
	} else {
		service->io = (struct robotcar_command_io){ 0 };
	}
}

enum robotcar_command_status robotcar_command_service_handle_frame(
	struct robotcar_command_service *service, const struct robotcar_frame *frame)
{
	if ((service == NULL) || (frame == NULL)) {
		return ROBOTCAR_COMMAND_BAD_PAYLOAD;
	}

	switch (frame->function) {
	case ROBOTCAR_FUNC_AUTO_REPORT:
		if (frame->payload_len < 2u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		service->settings.auto_report = frame->payload[0] != 0u;
		if (service->io.set_auto_report != NULL) {
			service->io.set_auto_report(service->io.user,
						    service->settings.auto_report);
		}
		save_if_requested(service, frame->payload[1]);
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_BEEP:
		if (frame->payload_len < 2u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if (service->io.set_beep != NULL) {
			service->io.set_beep(service->io.user, read_le16(frame->payload));
		}
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_PWM_SERVO:
		if (frame->payload_len < 2u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if ((frame->payload[0] == 0u) ||
		    (frame->payload[0] > ROBOTCAR_PWM_SERVO_COUNT)) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if (service->io.set_pwm_servo != NULL) {
			service->io.set_pwm_servo(service->io.user,
						  (uint8_t)(frame->payload[0] - 1u),
						  frame->payload[1]);
		}
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_PWM_SERVO_ALL:
		if (frame->payload_len < 4u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if (service->io.set_pwm_servo_all != NULL) {
			service->io.set_pwm_servo_all(service->io.user, frame->payload);
		}
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_RGB:
		if (frame->payload_len < 4u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if (service->io.set_rgb != NULL) {
			service->io.set_rgb(service->io.user, frame->payload[0],
					    frame->payload[1], frame->payload[2],
					    frame->payload[3]);
		}
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_RGB_EFFECT:
		if (frame->payload_len < 2u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if (service->io.set_rgb_effect != NULL) {
			service->io.set_rgb_effect(
				service->io.user, frame->payload[0], frame->payload[1],
				frame->payload_len >= 3u ? frame->payload[2] : 0u);
		}
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_RESET_STATE:
		if (frame->payload_len < 1u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if ((frame->payload[0] == ROBOTCAR_SAVE_VERIFY) &&
		    (service->io.reset_state != NULL)) {
			service->io.reset_state(service->io.user);
		}
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_MOTOR: {
		if (frame->payload_len < 4u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		int16_t pwm[4];

		for (size_t i = 0; i < 4u; i++) {
			pwm[i] = motor_percent_to_pwm(service->settings.car_type,
						      (int8_t)frame->payload[i]);
		}
		if (service->io.set_motor_pwm != NULL) {
			service->io.set_motor_pwm(service->io.user, pwm);
		}
		return ROBOTCAR_COMMAND_OK;
	}

	case ROBOTCAR_FUNC_CAR_RUN:
		if (frame->payload_len < 4u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if (service->io.set_car_run != NULL) {
			service->io.set_car_run(service->io.user, frame->payload[1],
					       read_le16(&frame->payload[2]),
					       (frame->payload[0] & 0x80u) != 0u);
		}
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_MOTION: {
		if (frame->payload_len < 7u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		const bool yaw_adjust = (frame->payload[0] & 0x80u) != 0u;
		const struct robotcar_motion_command command = {
			.vx = read_le_i16(&frame->payload[1]),
			.vy = read_le_i16(&frame->payload[3]),
			.vz = read_le_i16(&frame->payload[5]),
		};

		if (service->io.set_motion != NULL) {
			service->io.set_motion(service->io.user, command, yaw_adjust);
		}
		return ROBOTCAR_COMMAND_OK;
	}

	case ROBOTCAR_FUNC_SET_MOTOR_PID:
		if (frame->payload_len < 7u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		service->settings.motor_pid =
			(struct robotcar_pid_gains){
				.kp = robotcar_settings_decode_gain(
					read_le16(&frame->payload[0])),
				.ki = robotcar_settings_decode_gain(
					read_le16(&frame->payload[2])),
				.kd = robotcar_settings_decode_gain(
					read_le16(&frame->payload[4])),
			};
		save_if_requested(service, frame->payload[6]);
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_SET_YAW_PID:
		if (frame->payload_len < 7u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		service->settings.yaw_pid =
			(struct robotcar_pid_gains){
				.kp = robotcar_settings_decode_gain(
					read_le16(&frame->payload[0])),
				.ki = robotcar_settings_decode_gain(
					read_le16(&frame->payload[2])),
				.kd = robotcar_settings_decode_gain(
					read_le16(&frame->payload[4])),
			};
		save_if_requested(service, frame->payload[6]);
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_CAR_TYPE:
		if (frame->payload_len < 2u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if (!robotcar_settings_valid_car_type(
			    (enum robotcar_car_type)frame->payload[0])) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		robotcar_settings_apply_car_type(
			&service->settings, (enum robotcar_car_type)frame->payload[0]);
		save_if_requested(service, frame->payload[1]);
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_UART_SERVO: {
		uint8_t packet[ROBOTCAR_BUS_SERVO_MOVE_PACKET_SIZE];

		if (frame->payload_len < 5u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		const uint8_t id = frame->payload[0];
		const int16_t offset = robotcar_bus_servo_median_offset(
			id, service->settings.arm_median);
		const int len = robotcar_bus_servo_pack_move(
			id, read_le16(&frame->payload[1]), read_le16(&frame->payload[3]),
			offset, packet, sizeof(packet));

		if (len < 0) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		return send_bus_packet(service, packet, (size_t)len);
	}

	case ROBOTCAR_FUNC_UART_SERVO_ID: {
		uint8_t packet[ROBOTCAR_BUS_SERVO_SIMPLE_PACKET_SIZE];

		if (frame->payload_len < 1u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		const int len = robotcar_bus_servo_pack_set_id(
			frame->payload[0], packet, sizeof(packet));

		if (len < 0) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		return send_bus_packet(service, packet, (size_t)len);
	}

	case ROBOTCAR_FUNC_UART_SERVO_TORQUE: {
		uint8_t packet[ROBOTCAR_BUS_SERVO_SIMPLE_PACKET_SIZE];

		if (frame->payload_len < 1u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		const int len = robotcar_bus_servo_pack_torque(
			frame->payload[0] != 0u, packet, sizeof(packet));

		if (len < 0) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		return send_bus_packet(service, packet, (size_t)len);
	}

	case ROBOTCAR_FUNC_ARM_CTRL: {
		uint16_t values[ROBOTCAR_BUS_SERVO_MAX_COUNT];
		int16_t offsets[ROBOTCAR_BUS_SERVO_MAX_COUNT];
		uint8_t packet[ROBOTCAR_BUS_SERVO_SYNC_PACKET_SIZE];

		if (frame->payload_len < 14u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		for (size_t i = 0; i < ROBOTCAR_BUS_SERVO_MAX_COUNT; i++) {
			values[i] = read_le16(&frame->payload[i * 2u]);
			offsets[i] = robotcar_bus_servo_median_offset(
				(uint8_t)(i + 1u), service->settings.arm_median);
		}
		const int len = robotcar_bus_servo_pack_sync_move(
			values, offsets, read_le16(&frame->payload[12]), packet,
			sizeof(packet));

		if (len < 0) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		return send_bus_packet(service, packet, (size_t)len);
	}

	case ROBOTCAR_FUNC_AKM_DEF_ANGLE:
		if (frame->payload_len < 3u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if (frame->payload[0] != 1u) {
			return ROBOTCAR_COMMAND_OK;
		}
		if (frame->payload[1] > 180u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		service->settings.ackerman_default_angle = frame->payload[1];
		if (service->io.set_ackerman_default_angle != NULL) {
			service->io.set_ackerman_default_angle(service->io.user,
							      frame->payload[1]);
		}
		save_if_requested(service, frame->payload[2]);
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_AKM_STEER_ANGLE:
		if (frame->payload_len < 2u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if (service->io.set_ackerman_steering == NULL) {
			return ROBOTCAR_COMMAND_OK;
		}
		if (frame->payload[0] == 1u) {
			service->io.set_ackerman_steering(service->io.user,
							 (int8_t)frame->payload[1],
							 false);
		} else if (frame->payload[0] == 0x81u) {
			service->io.set_ackerman_steering(service->io.user,
							 (int8_t)frame->payload[1],
							 true);
		}
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_REQUEST_DATA:
		if (frame->payload_len < 2u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if (service->io.request_data != NULL) {
			service->io.request_data(service->io.user, frame->payload[0],
						frame->payload[1], &service->settings);
		}
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_CAN_RX_BEEP:
		if (frame->payload_len < 1u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if (service->io.set_can_rx_beep != NULL) {
			service->io.set_can_rx_beep(service->io.user,
						   frame->payload[0] != 0u);
		}
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_OLED_FLAG:
		if (frame->payload_len < 1u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if (service->io.set_oled_flag != NULL) {
			service->io.set_oled_flag(service->io.user, frame->payload[0]);
		}
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_RESET_FLASH:
		if (frame->payload_len < 1u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if (frame->payload[0] == ROBOTCAR_SAVE_VERIFY) {
			robotcar_settings_defaults(&service->settings);
			if (service->io.reset_flash != NULL) {
				service->io.reset_flash(service->io.user);
			}
		}
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_TEST_MODE:
		if (frame->payload_len < 2u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if ((frame->payload[1] == ROBOTCAR_SAVE_VERIFY) &&
		    (service->io.set_test_mode != NULL)) {
			service->io.set_test_mode(service->io.user, frame->payload[0]);
		}
		return ROBOTCAR_COMMAND_OK;

	case ROBOTCAR_FUNC_TEST_CLEAR_YAW:
		if (frame->payload_len < 1u) {
			return ROBOTCAR_COMMAND_BAD_PAYLOAD;
		}
		if ((frame->payload[0] == 1u) && (service->io.clear_yaw != NULL)) {
			service->io.clear_yaw(service->io.user);
		}
		return ROBOTCAR_COMMAND_OK;

	default:
		return ROBOTCAR_COMMAND_UNSUPPORTED;
	}
}
