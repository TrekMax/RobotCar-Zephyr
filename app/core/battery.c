#include "robotcar/battery.h"

void robotcar_battery_init(struct robotcar_battery_monitor *monitor,
			   enum robotcar_car_type car_type)
{
	(void)monitor;
	(void)car_type;
}

uint8_t robotcar_battery_low_threshold(enum robotcar_car_type car_type)
{
	(void)car_type;
	return 0u;
}

uint8_t robotcar_battery_over_threshold(enum robotcar_car_type car_type)
{
	(void)car_type;
	return 0u;
}

enum robotcar_battery_state robotcar_battery_update(
	struct robotcar_battery_monitor *monitor, uint8_t voltage_z10)
{
	(void)monitor;
	(void)voltage_z10;
	return ROBOTCAR_BATTERY_NORMAL;
}
