#include "robotcar_zephyr_io.h"

#include "robotcar/battery.h"
#include "robotcar/beep.h"
#include "robotcar/button.h"
#include "robotcar/control_service.h"
#include "robotcar/encoder.h"
#include "robotcar/imu.h"
#include "robotcar/motor_pwm.h"
#include "robotcar/motion.h"
#include "robotcar/motion_safety.h"
#include "robotcar/oled.h"
#include "robotcar/rgb.h"
#include "robotcar/status_led.h"
#include "robotcar_battery_adc.h"
#include "robotcar_beep.h"
#include "robotcar_button.h"
#include "robotcar_encoder.h"
#include "robotcar_icm20948.h"
#include "robotcar_led.h"
#include "robotcar_motor_pwm.h"
#include "robotcar_oled.h"
#include "robotcar_pwm_servo.h"
#include "robotcar_rgb_strip.h"
#include "robotcar_settings_storage.h"

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#if DT_NODE_HAS_STATUS(DT_ALIAS(host_uart), okay)
#define HOST_UART_NODE DT_ALIAS(host_uart)
static const struct device *const host_uart = DEVICE_DT_GET(HOST_UART_NODE);
#else
static const struct device *const host_uart;
#endif

#if DT_NODE_HAS_STATUS(DT_ALIAS(servo_uart), okay)
#define SERVO_UART_NODE DT_ALIAS(servo_uart)
static const struct device *const servo_uart = DEVICE_DT_GET(SERVO_UART_NODE);
#else
static const struct device *const servo_uart;
#endif

#define ROBOTCAR_VERSION_MAJOR 3u
#define ROBOTCAR_VERSION_MINOR 5u
#define ROBOTCAR_LED_TICK_DIVIDER 10u
#define ROBOTCAR_IMU_TICK_MS 10u

struct robotcar_zephyr_io_state {
	bool auto_report;
	bool can_rx_beep;
	uint8_t oled_flag;
	uint8_t test_mode;
	bool control_initialized;
	bool battery_adc_ready;
	bool beep_gpio_ready;
	bool button_ready;
	bool led_gpio_ready;
	bool pwm_servo_ready;
	bool rgb_strip_ready;
	bool oled_ready;
	bool imu_ready;
	bool motion_active;
	bool yaw_adjust_requested;
	uint8_t led_tick_divider;
	int16_t motor_pwm[4];
	float wheel_speed[4];
	int16_t ackerman_steering_angle;
	struct robotcar_motion_command motion_command;
	struct robotcar_settings active_settings;
	struct robotcar_control_service control;
	struct robotcar_motion_safety_state safety;
	struct robotcar_battery_monitor battery;
	struct robotcar_beep_state beep;
	struct robotcar_button_state button;
	struct robotcar_status_led_state status_led;
	struct robotcar_oled_state oled;
	struct robotcar_imu_attitude_estimator imu_attitude;
	struct robotcar_report_snapshot report_snapshot;
	struct robotcar_encoder_state encoder;
	struct robotcar_rgb_state rgb;
};

static struct robotcar_zephyr_io_state io_state = {
	.auto_report = true,
};

static int send_report_packet(void *user, const uint8_t *packet, size_t len);

static bool motion_command_is_zero(struct robotcar_motion_command command)
{
	return (command.vx == 0) && (command.vy == 0) && (command.vz == 0);
}

static bool motor_pid_gains_equal(struct robotcar_pid_gains left,
				  struct robotcar_pid_gains right)
{
	return (left.kp == right.kp) && (left.ki == right.ki) &&
	       (left.kd == right.kd);
}

static float current_yaw_rad(const struct robotcar_zephyr_io_state *state)
{
	if (state == NULL) {
		return 0.0f;
	}

	return (float)state->report_snapshot.attitude.yaw_z10000 / 10000.0f;
}

static bool control_settings_changed(
	const struct robotcar_zephyr_io_state *state,
	const struct robotcar_settings *settings)
{
	return !state->control_initialized ||
	       (state->active_settings.car_type != settings->car_type) ||
	       (state->active_settings.ackerman_default_angle !=
		settings->ackerman_default_angle) ||
	       !motor_pid_gains_equal(state->active_settings.motor_pid,
				      settings->motor_pid) ||
	       !motor_pid_gains_equal(state->active_settings.yaw_pid,
				      settings->yaw_pid);
}

static void configure_control_if_needed(struct robotcar_zephyr_io_state *state,
					const struct robotcar_settings *settings)
{
	if ((state == NULL) || (settings == NULL) ||
	    !control_settings_changed(state, settings)) {
		return;
	}

	state->active_settings = *settings;
	robotcar_control_service_init(&state->control, &state->active_settings);
	state->control_initialized = true;
	if (state->motion_active) {
		(void)robotcar_control_service_set_motion(&state->control,
							  state->motion_command);
		(void)robotcar_control_service_set_yaw_adjust(
			&state->control, state->yaw_adjust_requested,
			current_yaw_rad(state));
	}
}

static int16_t clamp_ackerman_steering(int16_t angle)
{
	if (angle > (int16_t)ROBOTCAR_ACKERMAN_ANGLE_LIMIT) {
		return (int16_t)ROBOTCAR_ACKERMAN_ANGLE_LIMIT;
	}
	if (angle < -(int16_t)ROBOTCAR_ACKERMAN_ANGLE_LIMIT) {
		return -(int16_t)ROBOTCAR_ACKERMAN_ANGLE_LIMIT;
	}
	return angle;
}

static void set_ackerman_servo_angle(struct robotcar_zephyr_io_state *state,
				     int16_t steering_angle)
{
	int16_t angle;
	uint8_t servo_angle;

	if (state == NULL) {
		return;
	}

	state->ackerman_steering_angle = clamp_ackerman_steering(steering_angle);
	angle = (int16_t)state->active_settings.ackerman_default_angle +
		state->ackerman_steering_angle;
	if (angle < 0) {
		angle = 0;
	} else if (angle > 180) {
		angle = 180;
	}
	servo_angle = (uint8_t)angle;
	if (state->pwm_servo_ready) {
		(void)robotcar_zephyr_pwm_servo_set_angle(0u, servo_angle);
	}
}

static void update_ackerman_steering_from_motion(
	struct robotcar_zephyr_io_state *state,
	struct robotcar_motion_command command)
{
	struct robotcar_motion_output output;

	if ((state == NULL) ||
	    (state->active_settings.car_type != ROBOTCAR_CAR_ACKERMAN)) {
		return;
	}

	if (robotcar_motion_compute_wheel_speeds(ROBOTCAR_CAR_ACKERMAN, command,
						 &output) == 0) {
		set_ackerman_servo_angle(state, output.steering_angle);
	}
}

static void stop_motors(struct robotcar_zephyr_io_state *state)
{
	const int16_t stopped_pwm[ROBOTCAR_MOTION_MOTOR_COUNT] = { 0 };

	if (state != NULL) {
		const uint8_t voltage_z10 = state->report_snapshot.speed.voltage_z10;

		state->motion_active = false;
		state->yaw_adjust_requested = false;
		robotcar_motion_safety_disarm(&state->safety);
		state->report_snapshot.speed =
			(struct robotcar_report_speed){ .voltage_z10 = voltage_z10 };
		for (size_t i = 0; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
			state->motor_pwm[i] = 0;
		}
	}
	(void)robotcar_zephyr_motor_pwm_set(stopped_pwm);
}

static void configure_battery_if_needed(struct robotcar_zephyr_io_state *state,
					const struct robotcar_settings *settings)
{
	if ((state == NULL) || (settings == NULL) ||
	    (state->battery.car_type == settings->car_type)) {
		return;
	}

	robotcar_battery_init(&state->battery, settings->car_type);
}

static void update_battery_report(struct robotcar_zephyr_io_state *state)
{
	uint8_t voltage_z10;

	if ((state == NULL) || !state->battery_adc_ready ||
	    (robotcar_zephyr_battery_read_z10(&voltage_z10) != 0)) {
		return;
	}

	state->report_snapshot.speed.voltage_z10 = voltage_z10;
	if (robotcar_battery_update(&state->battery, voltage_z10) !=
	    ROBOTCAR_BATTERY_NORMAL) {
		stop_motors(state);
	}
}

static int16_t speed_to_report_value(float speed)
{
	if (speed > 32767.0f) {
		return 32767;
	}
	if (speed < -32768.0f) {
		return -32768;
	}
	return (int16_t)speed;
}

static bool update_encoder_report(struct robotcar_zephyr_io_state *state,
				  enum robotcar_car_type car_type)
{
	struct robotcar_motion_odometry odometry;

	if (robotcar_zephyr_encoder_sample(car_type, &state->encoder) != 0) {
		return false;
	}

	for (size_t i = 0; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
		state->report_snapshot.encoder[i] = state->encoder.total[i];
	}

	if (robotcar_motion_encoder_offsets_to_speed(car_type, state->encoder.offset,
						    100.0f,
						    state->wheel_speed) != 0) {
		return true;
	}
	if (robotcar_motion_estimate_odometry(car_type, state->wheel_speed,
					     state->ackerman_steering_angle,
					     &odometry) != 0) {
		return true;
	}

	state->report_snapshot.speed.vx = speed_to_report_value(odometry.vx);
	state->report_snapshot.speed.vy = speed_to_report_value(odometry.vy);
	state->report_snapshot.speed.vz = speed_to_report_value(odometry.vz);
	return true;
}

static void update_imu_snapshot(struct robotcar_zephyr_io_state *state)
{
	struct robotcar_report_imu_raw raw;

	if (state == NULL) {
		return;
	}
	if (!state->imu_ready) {
		robotcar_imu_clear_snapshot(&state->report_snapshot);
		robotcar_imu_attitude_init(&state->imu_attitude);
		return;
	}
	if (robotcar_icm20948_sample(&raw) == 0) {
		robotcar_imu_update_icm20948_snapshot(&state->report_snapshot, &raw);
		(void)robotcar_imu_update_icm20948_attitude(
			&state->imu_attitude, &raw, ROBOTCAR_IMU_TICK_MS,
			&state->report_snapshot.attitude);
	}
}

static void update_closed_loop_control(struct robotcar_zephyr_io_state *state)
{
	int16_t pid_pwm[ROBOTCAR_MOTION_MOTOR_COUNT];
	int16_t output_pwm[ROBOTCAR_MOTION_MOTOR_COUNT];

	if ((state == NULL) || !state->motion_active ||
	    !state->control_initialized) {
		return;
	}

	(void)robotcar_control_service_update_yaw_adjust(
		&state->control, current_yaw_rad(state));

	if (robotcar_control_service_update_from_encoders(&state->control,
							 state->encoder.offset,
							 100.0f,
							 pid_pwm) != 0) {
		return;
	}

	for (size_t i = 0; i < ROBOTCAR_MOTION_MOTOR_COUNT; i++) {
		output_pwm[i] = robotcar_motor_pwm_apply_dead_zone(
			state->active_settings.car_type, pid_pwm[i]);
		state->motor_pwm[i] = output_pwm[i];
	}
	(void)robotcar_zephyr_motor_pwm_set(output_pwm);
}

static void handle_motion_safety_event(struct robotcar_zephyr_io_state *state,
				       uint8_t event)
{
	if ((state == NULL) || (event == ROBOTCAR_MOTION_SAFETY_NONE)) {
		return;
	}

	printk("motion safety event=0x%02x\n", event);
	stop_motors(state);
}

static void update_beep_output(struct robotcar_zephyr_io_state *state)
{
	if ((state == NULL) || !state->beep_gpio_ready) {
		return;
	}

	(void)robotcar_zephyr_beep_set(robotcar_beep_is_on(&state->beep));
}

void robotcar_zephyr_io_notify_can_rx(void)
{
	if (!io_state.can_rx_beep) {
		return;
	}

	robotcar_beep_set(&io_state.beep, 50u);
	update_beep_output(&io_state);
}

static void update_led_outputs(struct robotcar_zephyr_io_state *state)
{
	if ((state == NULL) || !state->led_gpio_ready) {
		return;
	}

	(void)robotcar_zephyr_led_set_status(
		robotcar_status_led_status_on(&state->status_led));
	(void)robotcar_zephyr_led_set_system(
		robotcar_status_led_system_on(&state->status_led));
}

static void update_status_led_heartbeat(struct robotcar_zephyr_io_state *state)
{
	if ((state == NULL) || !state->led_gpio_ready) {
		return;
	}

	state->led_tick_divider++;
	if (state->led_tick_divider < ROBOTCAR_LED_TICK_DIVIDER) {
		return;
	}
	state->led_tick_divider = 0u;

	if (robotcar_status_led_tick_100ms(&state->status_led)) {
		update_led_outputs(state);
	}
}

static void update_rgb_output(struct robotcar_zephyr_io_state *state)
{
	if ((state == NULL) || !state->rgb_strip_ready) {
		return;
	}

	(void)robotcar_rgb_strip_update(&state->rgb);
}

static void show_current_oled_page(struct robotcar_zephyr_io_state *state)
{
	if ((state == NULL) || !state->oled_ready) {
		return;
	}

	(void)robotcar_zephyr_oled_show_page(state->oled.flag,
					     &state->report_snapshot,
					     state->motor_pwm, state->test_mode);
}

static void update_oled_page(struct robotcar_zephyr_io_state *state)
{
	enum robotcar_oled_event event;

	if ((state == NULL) || !state->oled_ready) {
		return;
	}

	event = robotcar_oled_tick_10ms(&state->oled);
	if (event == ROBOTCAR_OLED_EVENT_CLEAR) {
		(void)robotcar_zephyr_oled_clear();
		return;
	}
	if (event == ROBOTCAR_OLED_EVENT_REFRESH) {
		(void)robotcar_zephyr_oled_show_page(state->oled.flag,
						     &state->report_snapshot,
						     state->motor_pwm,
						     state->test_mode);
	}
}

static void handle_button_event(struct robotcar_zephyr_io_state *state,
				enum robotcar_button_event event)
{
	if ((state == NULL) || (event == ROBOTCAR_BUTTON_EVENT_NONE)) {
		return;
	}
	if (event == ROBOTCAR_BUTTON_EVENT_SHORT_PRESS) {
		robotcar_beep_set(&state->beep, 50u);
		update_beep_output(state);
		return;
	}
	if (event == ROBOTCAR_BUTTON_EVENT_LONG_PRESS) {
		stop_motors(state);
		robotcar_beep_set(&state->beep, 1000u);
		update_beep_output(state);
	}
}

static void update_button(struct robotcar_zephyr_io_state *state)
{
	if ((state == NULL) || !state->button_ready) {
		return;
	}

	const bool pressed = robotcar_zephyr_button_is_pressed();
	const enum robotcar_button_event event =
		robotcar_button_update(&state->button, pressed);

	handle_button_event(state, event);
}

static void set_auto_report(void *user, bool enabled)
{
	struct robotcar_zephyr_io_state *state = user;

	state->auto_report = enabled;
}

static void set_beep(void *user, uint16_t duration_ms)
{
	struct robotcar_zephyr_io_state *state = user;

	robotcar_beep_set(&state->beep, duration_ms);
	update_beep_output(state);
	printk("beep %u ms\n", duration_ms);
}

static void set_motor_pwm(void *user, const int16_t pwm[4])
{
	struct robotcar_zephyr_io_state *state = user;

	state->motion_active = false;
	state->yaw_adjust_requested = false;
	robotcar_motion_safety_disarm(&state->safety);
	for (size_t i = 0; i < 4u; i++) {
		state->motor_pwm[i] = pwm[i];
	}
	const int ret = robotcar_zephyr_motor_pwm_set(pwm);

	printk("motor pwm %d %d %d %d\n", pwm[0], pwm[1], pwm[2], pwm[3]);
	if (ret != 0) {
		printk("motor pwm set failed %d\n", ret);
	}
}

static void set_pwm_servo(void *user, uint8_t index, uint8_t angle)
{
	const int ret = robotcar_zephyr_pwm_servo_set_angle(index, angle);

	ARG_UNUSED(user);
	printk("pwm servo index=%u angle=%u ret=%d\n", index, angle, ret);
}

static void set_pwm_servo_all(void *user, const uint8_t angles[4])
{
	const int ret = robotcar_zephyr_pwm_servo_set_all(angles);

	ARG_UNUSED(user);
	printk("pwm servo all ret=%d\n", ret);
}

static void set_rgb(void *user, uint8_t index, uint8_t red, uint8_t green,
		    uint8_t blue)
{
	struct robotcar_zephyr_io_state *state = user;

	if (robotcar_rgb_set_color(&state->rgb, index, red, green, blue) == 0) {
		update_rgb_output(state);
	}
	printk("rgb index=%u r=%u g=%u b=%u\n", index, red, green, blue);
}

static void set_motion(void *user, struct robotcar_motion_command command,
		       bool yaw_adjust)
{
	struct robotcar_zephyr_io_state *state = user;

	state->motion_command = command;
	state->yaw_adjust_requested = yaw_adjust;
	update_ackerman_steering_from_motion(state, command);
	if (motion_command_is_zero(command)) {
		(void)robotcar_control_service_set_motion(&state->control, command);
		(void)robotcar_control_service_set_yaw_adjust(
			&state->control, false, current_yaw_rad(state));
		stop_motors(state);
		return;
	}

	state->motion_active = true;
	robotcar_motion_safety_arm(&state->safety);
	if (state->control_initialized) {
		(void)robotcar_control_service_set_motion(&state->control, command);
		(void)robotcar_control_service_set_yaw_adjust(
			&state->control, yaw_adjust, current_yaw_rad(state));
	}
	printk("motion vx=%d vy=%d vz=%d yaw=%d\n", command.vx, command.vy,
	       command.vz, yaw_adjust ? 1 : 0);
}

static void set_ackerman_default_angle(void *user, uint8_t angle)
{
	struct robotcar_zephyr_io_state *state = user;

	state->active_settings.ackerman_default_angle = angle;
	set_ackerman_servo_angle(state, 0);
	printk("ackerman default angle=%u\n", angle);
}

static void set_ackerman_steering(void *user, int8_t angle, bool with_car)
{
	struct robotcar_zephyr_io_state *state = user;
	const int16_t steering = clamp_ackerman_steering(angle);

	set_ackerman_servo_angle(state, steering);
	if (with_car && (state->active_settings.car_type == ROBOTCAR_CAR_ACKERMAN) &&
	    state->motion_active) {
		state->motion_command.vy = (int16_t)-steering;
		state->motion_command.vz = 0;
		(void)robotcar_control_service_set_motion(&state->control,
							  state->motion_command);
	}
	printk("ackerman steering=%d with_car=%d\n", steering, with_car ? 1 : 0);
}

static void set_rgb_effect(void *user, uint8_t effect, uint8_t speed,
			   uint8_t color)
{
	struct robotcar_zephyr_io_state *state = user;

	if (robotcar_rgb_set_effect(&state->rgb, effect, speed) == 0) {
		if (effect == ROBOTCAR_RGB_NO_EFFECT) {
			robotcar_rgb_clear(&state->rgb);
			update_rgb_output(state);
		}
	}
	(void)robotcar_rgb_set_breathing_color(&state->rgb, color);
	printk("rgb effect=%u speed=%u color=%u\n", effect, speed, color);
}

static void set_car_run(void *user, uint8_t run_state, uint16_t speed,
			bool yaw_adjust)
{
	struct robotcar_zephyr_io_state *state = user;
	struct robotcar_motion_command command;

	if ((state == NULL) ||
	    (robotcar_motion_command_from_state(
		     state->active_settings.car_type,
		     (enum robotcar_motion_state)run_state, speed, &command) != 0)) {
		printk("car run state=%u speed=%u unsupported\n", run_state, speed);
		return;
	}

	set_motion(state, command, yaw_adjust);
	printk("car run state=%u speed=%u yaw=%d\n", run_state, speed,
	       yaw_adjust ? 1 : 0);
}

static void reset_state(void *user)
{
	struct robotcar_zephyr_io_state *state = user;

	state->report_snapshot.speed = (struct robotcar_report_speed){ 0 };
	robotcar_imu_clear_snapshot(&state->report_snapshot);
	robotcar_imu_attitude_init(&state->imu_attitude);
	robotcar_encoder_state_init(&state->encoder);
	for (size_t i = 0; i < 4u; i++) {
		state->motor_pwm[i] = 0;
		state->wheel_speed[i] = 0.0f;
		state->report_snapshot.encoder[i] = 0;
	}
	if (state->control_initialized) {
		robotcar_control_service_init(&state->control,
					      &state->active_settings);
	}
	state->yaw_adjust_requested = false;
	robotcar_beep_set(&state->beep, 0u);
	update_beep_output(state);
	stop_motors(state);
	robotcar_rgb_clear(&state->rgb);
	(void)robotcar_rgb_set_effect(&state->rgb, ROBOTCAR_RGB_NO_EFFECT,
				      ROBOTCAR_RGB_DEFAULT_SPEED);
	update_rgb_output(state);
	printk("reset state\n");
}

static int pack_u8_reply(uint8_t function, uint8_t value, uint8_t *packet,
			 size_t packet_size)
{
	const uint8_t payload[1] = { value };

	return robotcar_protocol_pack_serial(ROBOTCAR_PTO_REPLY_ID, function, payload,
					     sizeof(payload), packet, packet_size);
}

static void request_data(void *user, uint8_t request, uint8_t param,
			 const struct robotcar_settings *settings)
{
	struct robotcar_zephyr_io_state *state = user;
	uint8_t packet[ROBOTCAR_PROTOCOL_MAX_PAYLOAD + 5u];
	int len = -1;

	ARG_UNUSED(param);
	switch (request) {
	case ROBOTCAR_FUNC_VERSION:
		len = robotcar_report_pack_version(ROBOTCAR_VERSION_MAJOR,
						   ROBOTCAR_VERSION_MINOR, packet,
						   sizeof(packet));
		break;
	case ROBOTCAR_FUNC_AUTO_REPORT:
		len = robotcar_report_pack_speed(&state->report_snapshot.speed, packet,
						 sizeof(packet));
		break;
	case ROBOTCAR_FUNC_REPORT_ENCODER:
		len = robotcar_report_pack_encoder(state->report_snapshot.encoder, packet,
						   sizeof(packet));
		break;
	case ROBOTCAR_FUNC_REPORT_MPU_RAW:
		if (state->report_snapshot.imu_type == ROBOTCAR_REPORT_IMU_MPU9250) {
			len = robotcar_report_pack_imu_raw(
				ROBOTCAR_FUNC_REPORT_MPU_RAW,
				&state->report_snapshot.imu_raw, packet,
				sizeof(packet));
		}
		break;
	case ROBOTCAR_FUNC_REPORT_IMU_ATT:
		if (state->report_snapshot.imu_type != ROBOTCAR_REPORT_IMU_NONE) {
			len = robotcar_report_pack_attitude(
				&state->report_snapshot.attitude, packet,
				sizeof(packet));
		}
		break;
	case ROBOTCAR_FUNC_REPORT_ICM_RAW:
		if (state->report_snapshot.imu_type == ROBOTCAR_REPORT_IMU_ICM20948) {
			len = robotcar_report_pack_imu_raw(
				ROBOTCAR_FUNC_REPORT_ICM_RAW,
				&state->report_snapshot.imu_raw, packet,
				sizeof(packet));
		}
		break;
	case ROBOTCAR_FUNC_MOTOR:
		len = robotcar_report_pack_motor_pwm(state->motor_pwm, packet,
						     sizeof(packet));
		break;
	case ROBOTCAR_FUNC_SET_MOTOR_PID:
		if (settings != NULL) {
			len = robotcar_report_pack_pid(ROBOTCAR_FUNC_SET_MOTOR_PID,
						      &settings->motor_pid, packet,
						      sizeof(packet));
		}
		break;
	case ROBOTCAR_FUNC_SET_YAW_PID:
		if (settings != NULL) {
			len = robotcar_report_pack_pid(ROBOTCAR_FUNC_SET_YAW_PID,
						      &settings->yaw_pid, packet,
						      sizeof(packet));
		}
		break;
	case ROBOTCAR_FUNC_CAR_TYPE:
		if (settings != NULL) {
			len = robotcar_report_pack_car_type(settings->car_type, packet,
							   sizeof(packet));
		}
		break;
	case ROBOTCAR_FUNC_AKM_DEF_ANGLE:
		if (settings != NULL) {
			len = robotcar_report_pack_ackerman_default(
				(uint8_t)settings->ackerman_default_angle, packet,
				sizeof(packet));
		}
		break;
	case ROBOTCAR_FUNC_CAN_RX_BEEP:
		len = pack_u8_reply(ROBOTCAR_FUNC_CAN_RX_BEEP,
				    state->can_rx_beep ? 1u : 0u, packet,
				    sizeof(packet));
		break;
	case ROBOTCAR_FUNC_OLED_FLAG:
		len = pack_u8_reply(ROBOTCAR_FUNC_OLED_FLAG, state->oled_flag, packet,
				    sizeof(packet));
		break;
	case ROBOTCAR_FUNC_TEST_MODE:
		len = pack_u8_reply(ROBOTCAR_FUNC_TEST_MODE, state->test_mode, packet,
				    sizeof(packet));
		break;
	default:
		printk("request data func=0x%02x param=%u unsupported\n", request, param);
		break;
	}

	if (len > 0) {
		(void)send_report_packet(user, packet, (size_t)len);
	}
}

static void set_can_rx_beep(void *user, bool enabled)
{
	struct robotcar_zephyr_io_state *state = user;

	state->can_rx_beep = enabled;
	printk("can rx beep=%d\n", enabled ? 1 : 0);
}

static void set_oled_flag(void *user, uint8_t flag)
{
	struct robotcar_zephyr_io_state *state = user;

	if (robotcar_oled_set_flag(&state->oled, flag) == 0) {
		state->oled_flag = flag;
	} else {
		state->oled_flag = ROBOTCAR_OLED_FLAG_NO_DISPLAY;
	}
	if (state->oled.flag == ROBOTCAR_OLED_FLAG_NO_DISPLAY) {
		(void)robotcar_zephyr_oled_clear();
	} else {
		show_current_oled_page(state);
	}
	printk("oled flag=%u\n", state->oled_flag);
}

static void reset_flash(void *user)
{
	struct robotcar_zephyr_io_state *state = user;
	struct robotcar_settings defaults;
	const int ret = robotcar_zephyr_settings_reset();

	robotcar_settings_defaults(&defaults);
	if (state != NULL) {
		state->auto_report = defaults.auto_report;
		state->test_mode = defaults.test_mode;
	}
	printk("reset flash requested ret=%d\n", ret);
}

static void set_test_mode(void *user, uint8_t mode)
{
	struct robotcar_zephyr_io_state *state = user;

	state->test_mode = mode;
	printk("test mode=%u\n", mode);
}

static void clear_yaw(void *user)
{
	struct robotcar_zephyr_io_state *state = user;

	if (state == NULL) {
		return;
	}

	robotcar_imu_attitude_init(&state->imu_attitude);
	state->report_snapshot.attitude = (struct robotcar_report_attitude){ 0 };
	printk("clear yaw requested\n");
}

static int send_bus_servo(void *user, const uint8_t *data, size_t len)
{
	ARG_UNUSED(user);

	if ((data == NULL) || (servo_uart == NULL) || !device_is_ready(servo_uart)) {
		return -1;
	}
	for (size_t i = 0; i < len; i++) {
		uart_poll_out(servo_uart, data[i]);
	}
	return 0;
}

static void save_settings(void *user, const struct robotcar_settings *settings)
{
	ARG_UNUSED(user);
	const int ret = robotcar_zephyr_settings_save(settings);

	printk("settings save requested ret=%d\n", ret);
}

static int get_report_snapshot(void *user,
			       struct robotcar_report_snapshot *snapshot)
{
	struct robotcar_zephyr_io_state *state = user;

	if (snapshot == NULL) {
		return -1;
	}

	*snapshot = state->report_snapshot;
	return 0;
}

static int send_report_packet(void *user, const uint8_t *packet, size_t len)
{
	ARG_UNUSED(user);

	if ((packet == NULL) || (host_uart == NULL) || !device_is_ready(host_uart)) {
		return -1;
	}
	for (size_t i = 0; i < len; i++) {
		uart_poll_out(host_uart, packet[i]);
	}
	return 0;
}

void robotcar_zephyr_io_init(struct robotcar_command_io *io,
			     const struct robotcar_settings *initial_settings)
{
	if (io == NULL) {
		return;
	}

	robotcar_rgb_init(&io_state.rgb);
	robotcar_encoder_state_init(&io_state.encoder);
	robotcar_motion_safety_init(&io_state.safety);
	robotcar_beep_init(&io_state.beep);
	robotcar_button_init(&io_state.button);
	robotcar_status_led_init(&io_state.status_led);
	robotcar_oled_init(&io_state.oled);
	robotcar_imu_attitude_init(&io_state.imu_attitude);
	if (initial_settings != NULL) {
		io_state.active_settings = *initial_settings;
	} else {
		robotcar_settings_defaults(&io_state.active_settings);
	}
	robotcar_settings_sanitize(&io_state.active_settings);
	io_state.auto_report = io_state.active_settings.auto_report;
	io_state.test_mode = io_state.active_settings.test_mode;
	robotcar_battery_init(&io_state.battery, io_state.active_settings.car_type);
	robotcar_control_service_init(&io_state.control, &io_state.active_settings);
	io_state.control_initialized = true;
	io_state.battery_adc_ready = robotcar_zephyr_battery_adc_init() == 0;
	io_state.beep_gpio_ready = robotcar_zephyr_beep_init() == 0;
	io_state.button_ready = robotcar_zephyr_button_init() == 0;
	io_state.pwm_servo_ready = robotcar_zephyr_pwm_servo_init() == 0;
	if (io_state.active_settings.car_type == ROBOTCAR_CAR_ACKERMAN) {
		set_ackerman_servo_angle(&io_state, 0);
	}
	io_state.led_tick_divider = 0u;
	io_state.led_gpio_ready = robotcar_zephyr_led_init() == 0;
	update_led_outputs(&io_state);
	io_state.rgb_strip_ready = robotcar_rgb_strip_init() == 0;
	update_rgb_output(&io_state);
	io_state.oled_ready = robotcar_zephyr_oled_init() == 0;
	if (io_state.oled_ready) {
		(void)robotcar_zephyr_oled_show_boot(
			io_state.active_settings.car_type, ROBOTCAR_VERSION_MAJOR,
			ROBOTCAR_VERSION_MINOR);
	}
	io_state.imu_ready = robotcar_icm20948_init() == 0;
	if (!io_state.imu_ready) {
		robotcar_imu_clear_snapshot(&io_state.report_snapshot);
	}
	(void)robotcar_zephyr_motor_pwm_init();
	(void)robotcar_zephyr_encoder_init();
	*io = (struct robotcar_command_io){
		.user = &io_state,
		.set_auto_report = set_auto_report,
		.set_beep = set_beep,
		.set_pwm_servo = set_pwm_servo,
		.set_pwm_servo_all = set_pwm_servo_all,
		.set_rgb = set_rgb,
		.set_rgb_effect = set_rgb_effect,
		.set_motor_pwm = set_motor_pwm,
		.set_motion = set_motion,
		.set_car_run = set_car_run,
		.reset_state = reset_state,
		.request_data = request_data,
		.set_can_rx_beep = set_can_rx_beep,
		.set_oled_flag = set_oled_flag,
		.reset_flash = reset_flash,
		.set_test_mode = set_test_mode,
		.clear_yaw = clear_yaw,
		.set_ackerman_default_angle = set_ackerman_default_angle,
		.set_ackerman_steering = set_ackerman_steering,
		.send_bus_servo = send_bus_servo,
		.save_settings = save_settings,
	};
}

void robotcar_zephyr_report_io_init(struct robotcar_report_io *io)
{
	if (io == NULL) {
		return;
	}

	*io = (struct robotcar_report_io){
		.user = &io_state,
		.get_snapshot = get_report_snapshot,
		.send_packet = send_report_packet,
	};
}

bool robotcar_zephyr_io_auto_report_enabled(void)
{
	return io_state.auto_report;
}

void robotcar_zephyr_io_tick_10ms(const struct robotcar_settings *settings)
{
	if (robotcar_rgb_tick(&io_state.rgb)) {
		update_rgb_output(&io_state);
	}
	if (robotcar_beep_tick_10ms(&io_state.beep)) {
		update_beep_output(&io_state);
	}
	update_status_led_heartbeat(&io_state);
	update_button(&io_state);
	if (settings != NULL) {
		configure_control_if_needed(&io_state, settings);
		configure_battery_if_needed(&io_state, settings);
		update_battery_report(&io_state);
		update_imu_snapshot(&io_state);
		if (update_encoder_report(&io_state, settings->car_type)) {
			update_closed_loop_control(&io_state);
			const uint8_t event = robotcar_motion_safety_tick(
				&io_state.safety, io_state.motion_active,
				io_state.motor_pwm, io_state.encoder.offset);
			handle_motion_safety_event(&io_state, event);
		}
	}
	update_oled_page(&io_state);
}
