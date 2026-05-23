#include "robotcar/report_packet.h"

#include "robotcar/protocol.h"

static void write_le_u16(uint8_t *out, uint16_t value)
{
	out[0] = (uint8_t)(value & 0xffu);
	out[1] = (uint8_t)(value >> 8);
}

static void write_le16(uint8_t *out, int16_t value)
{
	write_le_u16(out, (uint16_t)value);
}

static void write_le32(uint8_t *out, int32_t value)
{
	const uint32_t raw = (uint32_t)value;

	out[0] = (uint8_t)(raw & 0xffu);
	out[1] = (uint8_t)((raw >> 8) & 0xffu);
	out[2] = (uint8_t)((raw >> 16) & 0xffu);
	out[3] = (uint8_t)(raw >> 24);
}

static int pack_reply(uint8_t function, const uint8_t *payload, uint8_t payload_len,
		      uint8_t *out, size_t out_size)
{
	return robotcar_protocol_pack_serial(ROBOTCAR_PTO_REPLY_ID, function, payload,
					     payload_len, out, out_size);
}

int robotcar_report_pack_version(uint8_t major, uint8_t minor, uint8_t *out,
				 size_t out_size)
{
	const uint8_t payload[2] = { major, minor };

	return pack_reply(ROBOTCAR_FUNC_VERSION, payload, sizeof(payload), out, out_size);
}

int robotcar_report_pack_speed(const struct robotcar_report_speed *speed,
			       uint8_t *out, size_t out_size)
{
	uint8_t payload[7];

	if (speed == NULL) {
		return -1;
	}

	write_le16(&payload[0], speed->vx);
	write_le16(&payload[2], speed->vy);
	write_le16(&payload[4], speed->vz);
	payload[6] = speed->voltage_z10;

	return pack_reply(ROBOTCAR_FUNC_REPORT_SPEED, payload, sizeof(payload), out,
			  out_size);
}

int robotcar_report_pack_encoder(const int32_t counts[4], uint8_t *out,
				 size_t out_size)
{
	uint8_t payload[16];

	if (counts == NULL) {
		return -1;
	}

	for (uint8_t i = 0u; i < 4u; i++) {
		write_le32(&payload[i * 4u], counts[i]);
	}

	return pack_reply(ROBOTCAR_FUNC_REPORT_ENCODER, payload, sizeof(payload), out,
			  out_size);
}

int robotcar_report_pack_imu_raw(uint8_t function,
				 const struct robotcar_report_imu_raw *raw,
				 uint8_t *out, size_t out_size)
{
	uint8_t payload[18];

	if ((raw == NULL) || ((function != ROBOTCAR_FUNC_REPORT_MPU_RAW) &&
			      (function != ROBOTCAR_FUNC_REPORT_ICM_RAW))) {
		return -1;
	}

	for (uint8_t i = 0u; i < 3u; i++) {
		write_le16(&payload[i * 2u], raw->gyro[i]);
		write_le16(&payload[6u + i * 2u], raw->accel[i]);
		write_le16(&payload[12u + i * 2u], raw->compass[i]);
	}

	return pack_reply(function, payload, sizeof(payload), out, out_size);
}

int robotcar_report_pack_attitude(const struct robotcar_report_attitude *attitude,
				  uint8_t *out, size_t out_size)
{
	uint8_t payload[6];

	if (attitude == NULL) {
		return -1;
	}

	write_le16(&payload[0], attitude->roll_z10000);
	write_le16(&payload[2], attitude->pitch_z10000);
	write_le16(&payload[4], attitude->yaw_z10000);

	return pack_reply(ROBOTCAR_FUNC_REPORT_IMU_ATT, payload, sizeof(payload), out,
			  out_size);
}

int robotcar_report_pack_car_type(enum robotcar_car_type car_type, uint8_t *out,
				  size_t out_size)
{
	const uint8_t payload[2] = { (uint8_t)car_type, 0u };

	if (!robotcar_settings_valid_car_type(car_type)) {
		return -1;
	}

	return pack_reply(ROBOTCAR_FUNC_CAR_TYPE, payload, sizeof(payload), out,
			  out_size);
}

int robotcar_report_pack_ackerman_default(uint8_t angle, uint8_t *out,
					  size_t out_size)
{
	const uint8_t payload[2] = { 1u, angle };

	if (angle > 180u) {
		return -1;
	}

	return pack_reply(ROBOTCAR_FUNC_AKM_DEF_ANGLE, payload, sizeof(payload), out,
			  out_size);
}

int robotcar_report_pack_pid(uint8_t function,
			     const struct robotcar_pid_gains *gains, uint8_t *out,
			     size_t out_size)
{
	uint8_t payload[6];

	if ((gains == NULL) || ((function != ROBOTCAR_FUNC_SET_MOTOR_PID) &&
				(function != ROBOTCAR_FUNC_SET_YAW_PID))) {
		return -1;
	}

	write_le_u16(&payload[0], robotcar_settings_encode_gain(gains->kp));
	write_le_u16(&payload[2], robotcar_settings_encode_gain(gains->ki));
	write_le_u16(&payload[4], robotcar_settings_encode_gain(gains->kd));

	return pack_reply(function, payload, sizeof(payload), out, out_size);
}

int robotcar_report_pack_motor_pwm(const int16_t pwm[4], uint8_t *out,
				   size_t out_size)
{
	uint8_t payload[8];

	if (pwm == NULL) {
		return -1;
	}

	for (uint8_t i = 0u; i < 4u; i++) {
		write_le16(&payload[i * 2u], pwm[i]);
	}

	return pack_reply(ROBOTCAR_FUNC_MOTOR, payload, sizeof(payload), out,
			  out_size);
}
