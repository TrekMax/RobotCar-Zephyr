#include "robotcar_rgb_strip.h"

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/led_strip.h>

#define RGB_STRIP_NODE DT_ALIAS(rgb_strip)

#if DT_NODE_HAS_STATUS(RGB_STRIP_NODE, okay)
static const struct device *const rgb_strip = DEVICE_DT_GET(RGB_STRIP_NODE);
#else
static const struct device *const rgb_strip;
#endif

int robotcar_rgb_strip_init(void)
{
	if (rgb_strip == NULL) {
		return -ENODEV;
	}
	if (!device_is_ready(rgb_strip)) {
		return -ENODEV;
	}
	return 0;
}

int robotcar_rgb_strip_update(const struct robotcar_rgb_state *state)
{
	struct led_rgb pixels[ROBOTCAR_RGB_COUNT];

	if ((state == NULL) || (rgb_strip == NULL)) {
		return -EINVAL;
	}
	if (!device_is_ready(rgb_strip)) {
		return -ENODEV;
	}

	for (uint8_t i = 0u; i < ROBOTCAR_RGB_COUNT; i++) {
		pixels[i] = (struct led_rgb){
			.r = state->pixel[i].red,
			.g = state->pixel[i].green,
			.b = state->pixel[i].blue,
		};
	}

	return led_strip_update_rgb(rgb_strip, pixels, ROBOTCAR_RGB_COUNT);
}
