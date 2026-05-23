#include "robotcar_battery_adc.h"

#include "robotcar/battery.h"

#include <errno.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>

#define BATTERY_ADC_NODE DT_ALIAS(battery_adc)
#define BATTERY_ADC_SAMPLE_COUNT 4u

static const struct adc_dt_spec battery_adc = ADC_DT_SPEC_GET(BATTERY_ADC_NODE);

int robotcar_zephyr_battery_adc_init(void)
{
	if (!adc_is_ready_dt(&battery_adc)) {
		return -ENODEV;
	}
	return adc_channel_setup_dt(&battery_adc);
}

int robotcar_zephyr_battery_read_z10(uint8_t *voltage_z10)
{
	if (voltage_z10 == NULL) {
		return -EINVAL;
	}

	uint32_t raw_sum = 0u;

	for (uint8_t i = 0u; i < BATTERY_ADC_SAMPLE_COUNT; i++) {
		uint16_t raw = 0u;
		struct adc_sequence sequence = {
			.buffer = &raw,
			.buffer_size = sizeof(raw),
		};
		const int ret = adc_sequence_init_dt(&battery_adc, &sequence);

		if (ret != 0) {
			return ret;
		}
		if (adc_read_dt(&battery_adc, &sequence) != 0) {
			return -EIO;
		}
		raw_sum += raw;
	}

	*voltage_z10 = robotcar_battery_adc_raw_to_z10(
		(uint16_t)(raw_sum / BATTERY_ADC_SAMPLE_COUNT));
	return 0;
}
