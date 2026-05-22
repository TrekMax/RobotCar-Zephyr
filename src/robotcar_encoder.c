#include "robotcar_encoder.h"

#include <errno.h>
#include <limits.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>

#define ENCODER_M1_NODE DT_ALIAS(encoder_m1)
#define ENCODER_M2_NODE DT_ALIAS(encoder_m2)
#define ENCODER_M3_NODE DT_ALIAS(encoder_m3)
#define ENCODER_M4_NODE DT_ALIAS(encoder_m4)

#define ENCODER_MODULUS(node_id) \
	(UINT16_MAX - (UINT16_MAX % DT_PROP(node_id, st_counts_per_revolution)))

static const struct device *const encoder_devices[ROBOTCAR_MOTION_MOTOR_COUNT] = {
	DEVICE_DT_GET(ENCODER_M1_NODE),
	DEVICE_DT_GET(ENCODER_M2_NODE),
	DEVICE_DT_GET(ENCODER_M3_NODE),
	DEVICE_DT_GET(ENCODER_M4_NODE),
};

static const uint32_t encoder_modulus[ROBOTCAR_MOTION_MOTOR_COUNT] = {
	ENCODER_MODULUS(ENCODER_M1_NODE),
	ENCODER_MODULUS(ENCODER_M2_NODE),
	ENCODER_MODULUS(ENCODER_M3_NODE),
	ENCODER_MODULUS(ENCODER_M4_NODE),
};

int robotcar_zephyr_encoder_init(void)
{
	for (size_t i = 0; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
		if (!device_is_ready(encoder_devices[i])) {
			return -ENODEV;
		}
	}
	return 0;
}

int robotcar_zephyr_encoder_sample(enum robotcar_car_type car_type,
				   struct robotcar_encoder_state *state)
{
	if (state == NULL) {
		return -EINVAL;
	}

	uint32_t raw[ROBOTCAR_MOTION_MOTOR_COUNT];

	for (size_t i = 0; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
		struct sensor_value value;
		int ret = sensor_sample_fetch(encoder_devices[i]);

		if (ret != 0) {
			return ret;
		}
		ret = sensor_channel_get(encoder_devices[i], SENSOR_CHAN_ENCODER_COUNT,
					 &value);
		if (ret != 0) {
			return ret;
		}
		raw[i] = (uint32_t)value.val1;
	}

	return robotcar_encoder_update(state, car_type, raw, encoder_modulus);
}
