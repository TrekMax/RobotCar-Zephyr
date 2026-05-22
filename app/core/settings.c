#include "robotcar/settings.h"

void robotcar_settings_defaults(struct robotcar_settings *settings)
{
	(void)settings;
}

bool robotcar_settings_valid_car_type(enum robotcar_car_type car_type)
{
	(void)car_type;
	return false;
}

void robotcar_settings_sanitize(struct robotcar_settings *settings)
{
	(void)settings;
}

void robotcar_settings_apply_car_type(struct robotcar_settings *settings,
				      enum robotcar_car_type car_type)
{
	(void)settings;
	(void)car_type;
}

uint16_t robotcar_settings_encode_gain(float gain)
{
	(void)gain;
	return 0;
}

float robotcar_settings_decode_gain(uint16_t encoded)
{
	(void)encoded;
	return 0.0f;
}
