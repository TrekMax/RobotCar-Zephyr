#include "robotcar_motor_pwm.h"

#include <errno.h>
#include <stddef.h>

#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>

#include "robotcar/motor_pwm.h"

static const struct pwm_dt_spec motor_outputs[4][2] = {
	{
		PWM_DT_SPEC_GET(DT_ALIAS(motor_m1a)),
		PWM_DT_SPEC_GET(DT_ALIAS(motor_m1b)),
	},
	{
		PWM_DT_SPEC_GET(DT_ALIAS(motor_m2a)),
		PWM_DT_SPEC_GET(DT_ALIAS(motor_m2b)),
	},
	{
		PWM_DT_SPEC_GET(DT_ALIAS(motor_m3a)),
		PWM_DT_SPEC_GET(DT_ALIAS(motor_m3b)),
	},
	{
		PWM_DT_SPEC_GET(DT_ALIAS(motor_m4a)),
		PWM_DT_SPEC_GET(DT_ALIAS(motor_m4b)),
	},
};

static uint32_t pulse_to_ns(const struct pwm_dt_spec *spec, uint16_t pulse)
{
	return (uint32_t)(((uint64_t)pulse * spec->period) /
			  ROBOTCAR_MOTOR_PWM_MAX_PULSE);
}

static int set_one_output(const struct pwm_dt_spec *spec, uint16_t pulse)
{
	return pwm_set_pulse_dt(spec, pulse_to_ns(spec, pulse));
}

int robotcar_zephyr_motor_pwm_init(void)
{
	for (size_t i = 0; i < 4u; i++) {
		for (size_t channel = 0; channel < 2u; channel++) {
			if (!pwm_is_ready_dt(&motor_outputs[i][channel])) {
				return -ENODEV;
			}
			const int ret = set_one_output(&motor_outputs[i][channel], 0);

			if (ret != 0) {
				return ret;
			}
		}
	}

	return 0;
}

int robotcar_zephyr_motor_pwm_set(const int16_t pwm[4])
{
	if (pwm == NULL) {
		return -EINVAL;
	}

	for (size_t i = 0; i < 4u; i++) {
		const struct robotcar_motor_pwm_pair pair =
			robotcar_motor_pwm_split_for_motor((uint8_t)i, pwm[i]);
		int ret = set_one_output(&motor_outputs[i][0], pair.forward);

		if (ret != 0) {
			return ret;
		}
		ret = set_one_output(&motor_outputs[i][1], pair.reverse);
		if (ret != 0) {
			return ret;
		}
	}

	return 0;
}
