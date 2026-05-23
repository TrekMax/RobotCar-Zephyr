#ifndef ROBOTCAR_BATTERY_H
#define ROBOTCAR_BATTERY_H

#include <stdbool.h>
#include <stdint.h>

#include "robotcar/settings.h"

#define ROBOTCAR_BATTERY_UNUSUAL_LIMIT 20u
#define ROBOTCAR_BATTERY_NORMAL_LOW_Z10 96u
#define ROBOTCAR_BATTERY_NORMAL_OVER_Z10 130u
#define ROBOTCAR_BATTERY_SUNRISE_LOW_Z10 65u
#define ROBOTCAR_BATTERY_SUNRISE_OVER_Z10 85u

enum robotcar_battery_state {
	ROBOTCAR_BATTERY_LOW = 0,
	ROBOTCAR_BATTERY_NORMAL = 1,
	ROBOTCAR_BATTERY_OVER_VOLTAGE = 2,
};

struct robotcar_battery_monitor {
	enum robotcar_car_type car_type;
	enum robotcar_battery_state state;
	uint8_t voltage_z10;
	uint8_t unusual_count;
	bool system_enabled;
};

void robotcar_battery_init(struct robotcar_battery_monitor *monitor,
			   enum robotcar_car_type car_type);
uint8_t robotcar_battery_low_threshold(enum robotcar_car_type car_type);
uint8_t robotcar_battery_over_threshold(enum robotcar_car_type car_type);
uint8_t robotcar_battery_adc_raw_to_z10(uint16_t raw);
enum robotcar_battery_state robotcar_battery_update(
	struct robotcar_battery_monitor *monitor, uint8_t voltage_z10);

#endif
