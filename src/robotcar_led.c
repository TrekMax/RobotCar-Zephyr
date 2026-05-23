#include "robotcar_led.h"

#include <errno.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>

#define STATUS_LED_NODE DT_ALIAS(led0)
#define SYSTEM_LED_NODE DT_ALIAS(led1)

#if DT_NODE_HAS_STATUS(STATUS_LED_NODE, okay)
static const struct gpio_dt_spec status_led =
	GPIO_DT_SPEC_GET(STATUS_LED_NODE, gpios);
#else
static const struct gpio_dt_spec status_led;
#endif

#if DT_NODE_HAS_STATUS(SYSTEM_LED_NODE, okay)
static const struct gpio_dt_spec system_led =
	GPIO_DT_SPEC_GET(SYSTEM_LED_NODE, gpios);
#else
static const struct gpio_dt_spec system_led;
#endif

static int configure_output_active(const struct gpio_dt_spec *led)
{
	if ((led == NULL) || (led->port == NULL)) {
		return -ENODEV;
	}
	if (!gpio_is_ready_dt(led)) {
		return -ENODEV;
	}
	return gpio_pin_configure_dt(led, GPIO_OUTPUT_ACTIVE);
}

static int set_led(const struct gpio_dt_spec *led, bool enabled)
{
	if ((led == NULL) || (led->port == NULL)) {
		return -ENODEV;
	}
	return gpio_pin_set_dt(led, enabled ? 1 : 0);
}

int robotcar_zephyr_led_init(void)
{
	int ret = configure_output_active(&status_led);

	if (ret != 0) {
		return ret;
	}

	return configure_output_active(&system_led);
}

int robotcar_zephyr_led_set_status(bool enabled)
{
	return set_led(&status_led, enabled);
}

int robotcar_zephyr_led_set_system(bool enabled)
{
	return set_led(&system_led, enabled);
}
