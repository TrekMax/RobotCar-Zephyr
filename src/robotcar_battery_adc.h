#ifndef ROBOTCAR_BATTERY_ADC_H
#define ROBOTCAR_BATTERY_ADC_H

#include <stdint.h>

int robotcar_zephyr_battery_adc_init(void);
int robotcar_zephyr_battery_read_z10(uint8_t *voltage_z10);

#endif
