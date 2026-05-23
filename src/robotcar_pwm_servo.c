#include "robotcar_pwm_servo.h"

#include <errno.h>
#include <stdint.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>

#define ROBOTCAR_PWM_SERVO_TICK_US 10u
#define ROBOTCAR_PWM_SERVO_PERIOD_US \
	(ROBOTCAR_PWM_SERVO_PERIOD_TICKS * ROBOTCAR_PWM_SERVO_TICK_US)
#define ROBOTCAR_PWM_SERVO_STACK_SIZE 512
#define ROBOTCAR_PWM_SERVO_THREAD_PRIORITY 5

static const struct gpio_dt_spec servo_gpios[ROBOTCAR_PWM_SERVO_COUNT] = {
	GPIO_DT_SPEC_GET_OR(DT_ALIAS(pwm_servo1), gpios, { 0 }),
	GPIO_DT_SPEC_GET_OR(DT_ALIAS(pwm_servo2), gpios, { 0 }),
	GPIO_DT_SPEC_GET_OR(DT_ALIAS(pwm_servo3), gpios, { 0 }),
	GPIO_DT_SPEC_GET_OR(DT_ALIAS(pwm_servo4), gpios, { 0 }),
};

static struct robotcar_pwm_servo_state servo_state;
static struct k_mutex servo_lock;
static bool servo_ready;
static bool servo_thread_started;
static struct k_thread servo_thread_data;
K_THREAD_STACK_DEFINE(servo_stack, ROBOTCAR_PWM_SERVO_STACK_SIZE);

static void set_all_outputs(int value)
{
	for (size_t i = 0; i < ROBOTCAR_PWM_SERVO_COUNT; i++) {
		(void)gpio_pin_set_dt(&servo_gpios[i], value);
	}
}

static void snapshot_pulses(uint16_t pulse_ticks[ROBOTCAR_PWM_SERVO_COUNT])
{
	k_mutex_lock(&servo_lock, K_FOREVER);
	for (size_t i = 0; i < ROBOTCAR_PWM_SERVO_COUNT; i++) {
		pulse_ticks[i] = servo_state.pulse_ticks[i];
	}
	k_mutex_unlock(&servo_lock);
}

static void run_servo_period(const uint16_t pulse_ticks[ROBOTCAR_PWM_SERVO_COUNT])
{
	uint16_t elapsed_ticks = 0u;

	set_all_outputs(1);
	while (true) {
		uint16_t next_ticks = ROBOTCAR_PWM_SERVO_PERIOD_TICKS;
		bool has_next = false;

		for (size_t i = 0; i < ROBOTCAR_PWM_SERVO_COUNT; i++) {
			if ((pulse_ticks[i] > elapsed_ticks) &&
			    (pulse_ticks[i] < next_ticks)) {
				next_ticks = pulse_ticks[i];
				has_next = true;
			}
		}
		if (!has_next) {
			break;
		}

		k_busy_wait((uint32_t)(next_ticks - elapsed_ticks) *
			    ROBOTCAR_PWM_SERVO_TICK_US);
		elapsed_ticks = next_ticks;
		for (size_t i = 0; i < ROBOTCAR_PWM_SERVO_COUNT; i++) {
			if (pulse_ticks[i] <= elapsed_ticks) {
				(void)gpio_pin_set_dt(&servo_gpios[i], 0);
			}
		}
	}

	set_all_outputs(0);
	if (elapsed_ticks < ROBOTCAR_PWM_SERVO_PERIOD_TICKS) {
		k_sleep(K_USEC((ROBOTCAR_PWM_SERVO_PERIOD_TICKS - elapsed_ticks) *
			       ROBOTCAR_PWM_SERVO_TICK_US));
	}
}

static void servo_thread(void *arg1, void *arg2, void *arg3)
{
	uint16_t pulse_ticks[ROBOTCAR_PWM_SERVO_COUNT];

	ARG_UNUSED(arg1);
	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	while (true) {
		if (!servo_ready) {
			k_sleep(K_MSEC(20));
			continue;
		}

		snapshot_pulses(pulse_ticks);
		run_servo_period(pulse_ticks);
	}
}

int robotcar_zephyr_pwm_servo_init(void)
{
	for (size_t i = 0; i < ROBOTCAR_PWM_SERVO_COUNT; i++) {
		if ((servo_gpios[i].port == NULL) ||
		    !device_is_ready(servo_gpios[i].port)) {
			return -ENODEV;
		}
		if (gpio_pin_configure_dt(&servo_gpios[i], GPIO_OUTPUT_INACTIVE) != 0) {
			return -EIO;
		}
	}

	k_mutex_init(&servo_lock);
	robotcar_pwm_servo_init(&servo_state);
	servo_ready = true;
	if (!servo_thread_started) {
		(void)k_thread_create(&servo_thread_data, servo_stack,
				      K_THREAD_STACK_SIZEOF(servo_stack),
				      servo_thread, NULL, NULL, NULL,
				      ROBOTCAR_PWM_SERVO_THREAD_PRIORITY, 0,
				      K_NO_WAIT);
		servo_thread_started = true;
	}
	return 0;
}

int robotcar_zephyr_pwm_servo_set_angle(uint8_t index, uint8_t angle)
{
	int ret;

	if (!servo_ready) {
		return -ENODEV;
	}

	k_mutex_lock(&servo_lock, K_FOREVER);
	ret = robotcar_pwm_servo_set_angle(&servo_state, index, angle);
	k_mutex_unlock(&servo_lock);
	return (ret == 0) ? 0 : -EINVAL;
}

int robotcar_zephyr_pwm_servo_set_all(const uint8_t angles[ROBOTCAR_PWM_SERVO_COUNT])
{
	int ret;

	if (!servo_ready) {
		return -ENODEV;
	}

	k_mutex_lock(&servo_lock, K_FOREVER);
	ret = robotcar_pwm_servo_set_all(&servo_state, angles);
	k_mutex_unlock(&servo_lock);
	return (ret == 0) ? 0 : -EINVAL;
}
