#include "robotcar/battery.h"

#include <stddef.h>

void robotcar_battery_init(struct robotcar_battery_monitor *monitor,
			   enum robotcar_car_type car_type)
{
	if (monitor == NULL) {
		return;
	}

	*monitor = (struct robotcar_battery_monitor){
		.car_type = car_type,
		.state = ROBOTCAR_BATTERY_NORMAL,
		.system_enabled = true,
	};
}

uint8_t robotcar_battery_low_threshold(enum robotcar_car_type car_type)
{
	return (car_type == ROBOTCAR_CAR_SUNRISE) ?
		       ROBOTCAR_BATTERY_SUNRISE_LOW_Z10 :
		       ROBOTCAR_BATTERY_NORMAL_LOW_Z10;
}

uint8_t robotcar_battery_over_threshold(enum robotcar_car_type car_type)
{
	return (car_type == ROBOTCAR_CAR_SUNRISE) ?
		       ROBOTCAR_BATTERY_SUNRISE_OVER_Z10 :
		       ROBOTCAR_BATTERY_NORMAL_OVER_Z10;
}

uint8_t robotcar_battery_adc_raw_to_z10(uint16_t raw)
{
	const float voltage_z10 =
		(float)raw * (3.30f / 4096.0f) * 4.03f * 10.0f;

	if (voltage_z10 > 255.0f) {
		return 255u;
	}
	return (uint8_t)voltage_z10;
}

enum robotcar_battery_state robotcar_battery_update(
	struct robotcar_battery_monitor *monitor, uint8_t voltage_z10)
{
	if (monitor == NULL) {
		return ROBOTCAR_BATTERY_NORMAL;
	}
	if (monitor->state != ROBOTCAR_BATTERY_NORMAL) {
		return monitor->state;
	}

	monitor->voltage_z10 = voltage_z10;

	const uint8_t low = robotcar_battery_low_threshold(monitor->car_type);
	const uint8_t over = robotcar_battery_over_threshold(monitor->car_type);
	bool unusual = false;
	enum robotcar_battery_state unusual_state = ROBOTCAR_BATTERY_NORMAL;

	if (voltage_z10 > over) {
		unusual = true;
		unusual_state = ROBOTCAR_BATTERY_OVER_VOLTAGE;
	} else if (voltage_z10 < low) {
		if ((monitor->car_type == ROBOTCAR_CAR_SUNRISE) ||
		    (voltage_z10 > ROBOTCAR_BATTERY_SUNRISE_OVER_Z10) ||
		    (voltage_z10 < ROBOTCAR_BATTERY_SUNRISE_LOW_Z10)) {
			unusual = true;
			unusual_state = ROBOTCAR_BATTERY_LOW;
		}
	} else {
		monitor->unusual_count = 0u;
	}

	if (unusual) {
		if (monitor->unusual_count <= ROBOTCAR_BATTERY_UNUSUAL_LIMIT) {
			monitor->unusual_count++;
		}
		if (monitor->unusual_count > ROBOTCAR_BATTERY_UNUSUAL_LIMIT) {
			monitor->state = unusual_state;
			monitor->system_enabled = false;
		}
	}

	return monitor->state;
}
