#include "robotcar_icm20948.h"

#include <errno.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>

#include "robotcar/imu.h"

#define ICM20948_NODE DT_ALIAS(imu_spi)

#define ICM20948_WHO_AM_I_VALUE 0xeau
#define ICM20948_REG_BANK_SEL 0x7fu
#define ICM20948_REG_WHO_AM_I 0x00u
#define ICM20948_REG_PWR_MGMT_1 0x06u
#define ICM20948_REG_PWR_MGMT_2 0x07u
#define ICM20948_REG_ACCEL_XOUT_H 0x2du
#define ICM20948_READ_FLAG 0x80u

#if DT_NODE_HAS_STATUS(ICM20948_NODE, okay)
static const struct spi_dt_spec icm20948_spi =
	SPI_DT_SPEC_GET(ICM20948_NODE,
			SPI_WORD_SET(8) | SPI_TRANSFER_MSB);
#else
static const struct spi_dt_spec icm20948_spi;
#endif

static int icm20948_read(uint8_t reg, uint8_t *data, size_t len)
{
	uint8_t tx[ROBOTCAR_IMU_ICM20948_SAMPLE_SIZE + 1u] = { 0 };
	uint8_t rx[ROBOTCAR_IMU_ICM20948_SAMPLE_SIZE + 1u] = { 0 };
	const struct spi_buf tx_buf = {
		.buf = tx,
		.len = len + 1u,
	};
	const struct spi_buf rx_buf = {
		.buf = rx,
		.len = len + 1u,
	};
	const struct spi_buf_set tx_set = {
		.buffers = &tx_buf,
		.count = 1u,
	};
	const struct spi_buf_set rx_set = {
		.buffers = &rx_buf,
		.count = 1u,
	};
	int ret;

	if ((data == NULL) ||
	    (len > ROBOTCAR_IMU_ICM20948_SAMPLE_SIZE)) {
		return -EINVAL;
	}

	tx[0] = reg | ICM20948_READ_FLAG;
	ret = spi_transceive_dt(&icm20948_spi, &tx_set, &rx_set);
	if (ret < 0) {
		return ret;
	}

	for (size_t i = 0; i < len; i++) {
		data[i] = rx[i + 1u];
	}

	return 0;
}

static int icm20948_write_u8(uint8_t reg, uint8_t value)
{
	uint8_t tx[2] = { reg, value };
	const struct spi_buf tx_buf = {
		.buf = tx,
		.len = sizeof(tx),
	};
	const struct spi_buf_set tx_set = {
		.buffers = &tx_buf,
		.count = 1u,
	};

	return spi_write_dt(&icm20948_spi, &tx_set);
}

int robotcar_icm20948_init(void)
{
	uint8_t whoami = 0u;
	int ret;

	if (!spi_is_ready_dt(&icm20948_spi)) {
		return -ENODEV;
	}

	ret = icm20948_write_u8(ICM20948_REG_BANK_SEL, 0x00u);
	if (ret < 0) {
		return ret;
	}
	ret = icm20948_write_u8(ICM20948_REG_PWR_MGMT_1, 0x80u);
	if (ret < 0) {
		return ret;
	}
	k_msleep(100);

	ret = icm20948_write_u8(ICM20948_REG_BANK_SEL, 0x00u);
	if (ret < 0) {
		return ret;
	}
	ret = icm20948_read(ICM20948_REG_WHO_AM_I, &whoami, 1u);
	if (ret < 0) {
		return ret;
	}
	if (whoami != ICM20948_WHO_AM_I_VALUE) {
		return -ENODEV;
	}

	ret = icm20948_write_u8(ICM20948_REG_PWR_MGMT_1, 0x01u);
	if (ret < 0) {
		return ret;
	}
	ret = icm20948_write_u8(ICM20948_REG_PWR_MGMT_2, 0x00u);
	if (ret < 0) {
		return ret;
	}
	k_msleep(10);

	return 0;
}

int robotcar_icm20948_sample(struct robotcar_report_imu_raw *raw)
{
	uint8_t sample[ROBOTCAR_IMU_ICM20948_SAMPLE_SIZE];
	int ret;

	if (raw == NULL) {
		return -EINVAL;
	}

	ret = icm20948_write_u8(ICM20948_REG_BANK_SEL, 0x00u);
	if (ret < 0) {
		return ret;
	}
	ret = icm20948_read(ICM20948_REG_ACCEL_XOUT_H, sample, sizeof(sample));
	if (ret < 0) {
		return ret;
	}

	return robotcar_imu_decode_icm20948_sample(sample, raw);
}
