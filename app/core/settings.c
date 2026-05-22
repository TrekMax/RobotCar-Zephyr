#include "robotcar/settings.h"

static const uint16_t default_arm_median[ROBOTCAR_BUS_SERVO_MAX_COUNT] = {
	ROBOTCAR_BUS_SERVO_MEDIAN_VALUE, ROBOTCAR_BUS_SERVO_MEDIAN_VALUE,
	ROBOTCAR_BUS_SERVO_MEDIAN_VALUE, ROBOTCAR_BUS_SERVO_MEDIAN_VALUE,
	ROBOTCAR_BUS_SERVO_MID_VAL_ID5, ROBOTCAR_BUS_SERVO_MID_VAL_ID6,
};

static bool gains_are_valid(struct robotcar_pid_gains gains)
{
	return (gains.kp >= 0.0f) && (gains.kp <= 10.0f) && (gains.ki >= 0.0f) &&
	       (gains.ki <= 10.0f) && (gains.kd >= 0.0f) && (gains.kd <= 10.0f);
}

static struct robotcar_pid_gains default_motor_gains(void)
{
	return (struct robotcar_pid_gains){
		.kp = ROBOTCAR_PID_DEF_KP,
		.ki = ROBOTCAR_PID_DEF_KI,
		.kd = ROBOTCAR_PID_DEF_KD,
	};
}

static struct robotcar_pid_gains sunrise_motor_gains(void)
{
	return (struct robotcar_pid_gains){
		.kp = ROBOTCAR_PID_SUNRISE_KP,
		.ki = ROBOTCAR_PID_SUNRISE_KI,
		.kd = ROBOTCAR_PID_SUNRISE_KD,
	};
}

static struct robotcar_pid_gains default_motor_gains_for(
	enum robotcar_car_type car_type)
{
	return (car_type == ROBOTCAR_CAR_SUNRISE) ? sunrise_motor_gains() :
						    default_motor_gains();
}

static struct robotcar_pid_gains default_yaw_gains(void)
{
	return (struct robotcar_pid_gains){
		.kp = ROBOTCAR_PID_YAW_DEF_KP,
		.ki = ROBOTCAR_PID_YAW_DEF_KI,
		.kd = ROBOTCAR_PID_YAW_DEF_KD,
	};
}

void robotcar_settings_defaults(struct robotcar_settings *settings)
{
	if (settings == NULL) {
		return;
	}

	*settings = (struct robotcar_settings){
		.version = ROBOTCAR_SETTINGS_VERSION,
		.car_type = ROBOTCAR_DEFAULT_CAR_TYPE,
		.auto_report = true,
		.motor_pid = default_motor_gains_for(ROBOTCAR_DEFAULT_CAR_TYPE),
		.yaw_pid = default_yaw_gains(),
		.ackerman_default_angle = ROBOTCAR_ACKERMAN_DEFAULT_ANGLE,
		.test_mode = 0,
	};
	for (size_t i = 0; i < ROBOTCAR_BUS_SERVO_MAX_COUNT; i++) {
		settings->arm_median[i] = default_arm_median[i];
	}
}

bool robotcar_settings_valid_car_type(enum robotcar_car_type car_type)
{
	switch (car_type) {
	case ROBOTCAR_CAR_MECANUM:
	case ROBOTCAR_CAR_MECANUM_MAX:
	case ROBOTCAR_CAR_MECANUM_MINI:
	case ROBOTCAR_CAR_FOURWHEEL:
	case ROBOTCAR_CAR_ACKERMAN:
	case ROBOTCAR_CAR_SUNRISE:
		return true;
	case ROBOTCAR_CAR_TYPE_NONE:
	default:
		return false;
	}
}

void robotcar_settings_sanitize(struct robotcar_settings *settings)
{
	if (settings == NULL) {
		return;
	}

	settings->version = ROBOTCAR_SETTINGS_VERSION;
	if (!robotcar_settings_valid_car_type(settings->car_type)) {
		settings->car_type = ROBOTCAR_DEFAULT_CAR_TYPE;
	}
	if (!gains_are_valid(settings->motor_pid)) {
		settings->motor_pid = default_motor_gains_for(settings->car_type);
	}
	if (!gains_are_valid(settings->yaw_pid)) {
		settings->yaw_pid = default_yaw_gains();
	}
	for (size_t i = 0; i < ROBOTCAR_BUS_SERVO_MAX_COUNT; i++) {
		if ((settings->arm_median[i] < ROBOTCAR_BUS_SERVO_MIN_VALUE) ||
		    (settings->arm_median[i] > ROBOTCAR_BUS_SERVO_MAX_VALUE)) {
			settings->arm_median[i] = default_arm_median[i];
		}
	}
	if (settings->ackerman_default_angle > 180u) {
		settings->ackerman_default_angle = ROBOTCAR_ACKERMAN_DEFAULT_ANGLE;
	}
	if (settings->test_mode > 1u) {
		settings->test_mode = 0u;
	}
}

void robotcar_settings_apply_car_type(struct robotcar_settings *settings,
				      enum robotcar_car_type car_type)
{
	if ((settings == NULL) || !robotcar_settings_valid_car_type(car_type)) {
		return;
	}

	settings->car_type = car_type;
	if (car_type == ROBOTCAR_CAR_SUNRISE) {
		settings->motor_pid = sunrise_motor_gains();
	}
}

uint16_t robotcar_settings_encode_gain(float gain)
{
	if (gain <= 0.0f) {
		return 0u;
	}
	const float encoded = gain * 1000.0f + 0.5f;

	if (encoded > 65535.0f) {
		return 65535u;
	}
	return (uint16_t)encoded;
}

float robotcar_settings_decode_gain(uint16_t encoded)
{
	return (float)encoded / 1000.0f;
}
