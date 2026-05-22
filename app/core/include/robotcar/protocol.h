#ifndef ROBOTCAR_PROTOCOL_H
#define ROBOTCAR_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ROBOTCAR_PTO_HEAD 0xFFu
#define ROBOTCAR_PTO_DEVICE_ID 0xFCu
#define ROBOTCAR_PTO_REPLY_ID 0xFBu
#define ROBOTCAR_SAVE_VERIFY 0x5Fu

#define ROBOTCAR_PROTOCOL_MAX_PAYLOAD 24u
#define ROBOTCAR_CAN_PAYLOAD_SIZE 5u
#define ROBOTCAR_CAN_DLC 8u
#define ROBOTCAR_CAN_STANDARD_ID 0x000Fu

enum robotcar_func {
	ROBOTCAR_FUNC_AUTO_REPORT = 0x01,
	ROBOTCAR_FUNC_BEEP = 0x02,
	ROBOTCAR_FUNC_PWM_SERVO = 0x03,
	ROBOTCAR_FUNC_PWM_SERVO_ALL = 0x04,
	ROBOTCAR_FUNC_RGB = 0x05,
	ROBOTCAR_FUNC_RGB_EFFECT = 0x06,
	ROBOTCAR_FUNC_REPORT_SPEED = 0x0A,
	ROBOTCAR_FUNC_REPORT_MPU_RAW = 0x0B,
	ROBOTCAR_FUNC_REPORT_IMU_ATT = 0x0C,
	ROBOTCAR_FUNC_REPORT_ENCODER = 0x0D,
	ROBOTCAR_FUNC_REPORT_ICM_RAW = 0x0E,
	ROBOTCAR_FUNC_RESET_STATE = 0x0F,
	ROBOTCAR_FUNC_MOTOR = 0x10,
	ROBOTCAR_FUNC_CAR_RUN = 0x11,
	ROBOTCAR_FUNC_MOTION = 0x12,
	ROBOTCAR_FUNC_SET_MOTOR_PID = 0x13,
	ROBOTCAR_FUNC_SET_YAW_PID = 0x14,
	ROBOTCAR_FUNC_CAR_TYPE = 0x15,
	ROBOTCAR_FUNC_UART_SERVO = 0x20,
	ROBOTCAR_FUNC_UART_SERVO_ID = 0x21,
	ROBOTCAR_FUNC_UART_SERVO_TORQUE = 0x22,
	ROBOTCAR_FUNC_ARM_CTRL = 0x23,
	ROBOTCAR_FUNC_ARM_OFFSET = 0x24,
	ROBOTCAR_FUNC_AKM_DEF_ANGLE = 0x30,
	ROBOTCAR_FUNC_AKM_STEER_ANGLE = 0x31,
	ROBOTCAR_FUNC_REQUEST_DATA = 0x50,
	ROBOTCAR_FUNC_VERSION = 0x51,
	ROBOTCAR_FUNC_NOW_YAW = 0x52,
	ROBOTCAR_FUNC_CAN_RX_BEEP = 0x60,
	ROBOTCAR_FUNC_OLED_FLAG = 0x70,
	ROBOTCAR_FUNC_RESET_FLASH = 0xA0,
	ROBOTCAR_FUNC_TEST_MODE = 0xA1,
	ROBOTCAR_FUNC_TEST_CLEAR_YAW = 0xA2,
};

enum robotcar_protocol_result {
	ROBOTCAR_PROTOCOL_WAITING = 0,
	ROBOTCAR_PROTOCOL_FRAME_READY,
	ROBOTCAR_PROTOCOL_FRAME_DROPPED,
};

struct robotcar_frame {
	uint8_t device_id;
	uint8_t function;
	uint8_t payload_len;
	uint8_t payload[ROBOTCAR_PROTOCOL_MAX_PAYLOAD];
};

struct robotcar_protocol_parser {
	uint8_t expected_device_id;
	uint8_t state;
	uint8_t index;
	uint8_t frame_len;
	uint8_t buffer[ROBOTCAR_PROTOCOL_MAX_PAYLOAD + 5u];
};

void robotcar_protocol_parser_init(struct robotcar_protocol_parser *parser,
				   uint8_t expected_device_id);
enum robotcar_protocol_result robotcar_protocol_parse_byte(
	struct robotcar_protocol_parser *parser, uint8_t byte,
	struct robotcar_frame *frame);

int robotcar_protocol_pack_serial(uint8_t device_id, uint8_t function,
				  const uint8_t *payload, uint8_t payload_len,
				  uint8_t *out, size_t out_size);

bool robotcar_protocol_parse_can(const uint8_t data[ROBOTCAR_CAN_DLC],
				 struct robotcar_frame *frame);
int robotcar_protocol_pack_can(uint8_t function,
			       const uint8_t payload[ROBOTCAR_CAN_PAYLOAD_SIZE],
			       uint8_t out[ROBOTCAR_CAN_DLC]);

uint8_t robotcar_protocol_checksum(const uint8_t *data, size_t len);

#endif
