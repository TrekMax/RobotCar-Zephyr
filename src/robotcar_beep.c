#include "robotcar_beep.h"

#include <errno.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>

#define BEEPER_NODE DT_ALIAS(beeper)

#if DT_NODE_HAS_STATUS(BEEPER_NODE, okay)
static const struct gpio_dt_spec beeper = GPIO_DT_SPEC_GET(BEEPER_NODE, gpios);
#else
static const struct gpio_dt_spec beeper;
#endif

int robotcar_zephyr_beep_init(void)
{
	if (beeper.port == NULL) {
		return -ENODEV;
	}
	if (!gpio_is_ready_dt(&beeper)) {
		return -ENODEV;
	}
	return gpio_pin_configure_dt(&beeper, GPIO_OUTPUT_INACTIVE);
}

int robotcar_zephyr_beep_set(bool enabled)
{
	if (beeper.port == NULL) {
		return -ENODEV;
	}
	return gpio_pin_set_dt(&beeper, enabled ? 1 : 0);
}
