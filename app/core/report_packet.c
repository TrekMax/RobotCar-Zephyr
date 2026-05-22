#include "robotcar/report_packet.h"

int robotcar_report_pack_version(uint8_t major, uint8_t minor, uint8_t *out,
				 size_t out_size)
{
	(void)major;
	(void)minor;
	(void)out;
	(void)out_size;
	return -1;
}

int robotcar_report_pack_speed(const struct robotcar_report_speed *speed,
			       uint8_t *out, size_t out_size)
{
	(void)speed;
	(void)out;
	(void)out_size;
	return -1;
}

int robotcar_report_pack_encoder(const int32_t counts[4], uint8_t *out,
				 size_t out_size)
{
	(void)counts;
	(void)out;
	(void)out_size;
	return -1;
}

int robotcar_report_pack_imu_raw(uint8_t function,
				 const struct robotcar_report_imu_raw *raw,
				 uint8_t *out, size_t out_size)
{
	(void)function;
	(void)raw;
	(void)out;
	(void)out_size;
	return -1;
}

int robotcar_report_pack_attitude(const struct robotcar_report_attitude *attitude,
				  uint8_t *out, size_t out_size)
{
	(void)attitude;
	(void)out;
	(void)out_size;
	return -1;
}
