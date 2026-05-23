#include "robotcar_button.h"

#include <errno.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>

#define KEY1_NODE DT_ALIAS(sw0)

#if DT_NODE_HAS_STATUS(KEY1_NODE, okay)
static const struct gpio_dt_spec key1 = GPIO_DT_SPEC_GET(KEY1_NODE, gpios);
#else
static const struct gpio_dt_spec key1;
#endif

int robotcar_zephyr_button_init(void)
{
	if (key1.port == NULL) {
		return -ENODEV;
	}
	if (!gpio_is_ready_dt(&key1)) {
		return -ENODEV;
	}
	return gpio_pin_configure_dt(&key1, GPIO_INPUT);
}

bool robotcar_zephyr_button_is_pressed(void)
{
	if (key1.port == NULL) {
		return false;
	}

	const int pressed = gpio_pin_get_dt(&key1);

	return pressed > 0;
}
