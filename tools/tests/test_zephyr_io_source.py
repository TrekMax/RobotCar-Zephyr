import re
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "src" / "robotcar_zephyr_io.c"
HEADER = ROOT / "src" / "robotcar_zephyr_io.h"
MAIN = ROOT / "src" / "main.c"
BATTERY_SOURCE = ROOT / "src" / "robotcar_battery_adc.c"
BATTERY_HEADER = ROOT / "src" / "robotcar_battery_adc.h"
BEEP_SOURCE = ROOT / "src" / "robotcar_beep.c"
BEEP_HEADER = ROOT / "src" / "robotcar_beep.h"
BUTTON_SOURCE = ROOT / "src" / "robotcar_button.c"
BUTTON_HEADER = ROOT / "src" / "robotcar_button.h"
LED_SOURCE = ROOT / "src" / "robotcar_led.c"
LED_HEADER = ROOT / "src" / "robotcar_led.h"
RGB_STRIP_SOURCE = ROOT / "src" / "robotcar_rgb_strip.c"
RGB_STRIP_HEADER = ROOT / "src" / "robotcar_rgb_strip.h"
OLED_SOURCE = ROOT / "src" / "robotcar_oled.c"
OLED_HEADER = ROOT / "src" / "robotcar_oled.h"
ICM20948_SOURCE = ROOT / "src" / "robotcar_icm20948.c"
ICM20948_HEADER = ROOT / "src" / "robotcar_icm20948.h"
SETTINGS_STORAGE_SOURCE = ROOT / "src" / "robotcar_settings_storage.c"
SETTINGS_STORAGE_HEADER = ROOT / "src" / "robotcar_settings_storage.h"
PWM_SERVO_SOURCE = ROOT / "src" / "robotcar_pwm_servo.c"
PWM_SERVO_HEADER = ROOT / "src" / "robotcar_pwm_servo.h"
CMAKE = ROOT / "CMakeLists.txt"


class ZephyrIoSourceTest(unittest.TestCase):
    def test_tick_receives_settings_from_command_service(self):
        header = HEADER.read_text(encoding="utf-8")
        main = MAIN.read_text(encoding="utf-8")

        self.assertIn(
            "void robotcar_zephyr_io_tick_10ms(const struct robotcar_settings *settings);",
            header,
        )
        self.assertIn("robotcar_zephyr_io_tick_10ms(&command_service.settings)", main)

    def test_settings_storage_adapter_files_are_part_of_firmware_build(self):
        cmake = CMAKE.read_text(encoding="utf-8")

        self.assertTrue(SETTINGS_STORAGE_SOURCE.exists())
        self.assertTrue(SETTINGS_STORAGE_HEADER.exists())
        source = SETTINGS_STORAGE_SOURCE.read_text(encoding="utf-8")

        self.assertIn("src/robotcar_settings_storage.c", cmake)
        self.assertIn("<zephyr/kvss/nvs.h>", source)
        self.assertIn("nvs_mount", source)
        self.assertIn("nvs_read", source)
        self.assertIn("nvs_write", source)
        self.assertIn("nvs_delete", source)
        self.assertIn("robotcar_settings_sanitize", source)

    def test_main_loads_persisted_settings_before_services_start(self):
        main = MAIN.read_text(encoding="utf-8")

        self.assertIn('"robotcar_settings_storage.h"', main)
        self.assertIn("struct robotcar_settings initial_settings", main)
        self.assertIn("robotcar_zephyr_settings_load(&initial_settings)", main)
        self.assertIn("robotcar_zephyr_io_init(&io, &initial_settings)", main)
        self.assertIn(
            "robotcar_command_service_init(&command_service, &initial_settings, &io)",
            main,
        )

    def test_io_init_uses_initial_settings_and_persists_callbacks(self):
        header = HEADER.read_text(encoding="utf-8")
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn(
            "void robotcar_zephyr_io_init(struct robotcar_command_io *io, "
            "const struct robotcar_settings *initial_settings);",
            header,
        )
        self.assertIn("robotcar_settings_sanitize(&io_state.active_settings)", source)
        self.assertIn("io_state.auto_report = io_state.active_settings.auto_report", source)
        self.assertIn("robotcar_zephyr_settings_save(settings)", source)
        self.assertIn("robotcar_zephyr_settings_reset()", source)

    def test_pwm_servo_adapter_files_are_part_of_firmware_build(self):
        cmake = CMAKE.read_text(encoding="utf-8")

        self.assertTrue(PWM_SERVO_SOURCE.exists())
        self.assertTrue(PWM_SERVO_HEADER.exists())
        source = PWM_SERVO_SOURCE.read_text(encoding="utf-8")

        self.assertIn("app/core/pwm_servo.c", cmake)
        self.assertIn("src/robotcar_pwm_servo.c", cmake)
        self.assertIn("GPIO_DT_SPEC_GET_OR", source)
        self.assertIn("ROBOTCAR_PWM_SERVO_PERIOD_TICKS", source)
        self.assertIn("k_busy_wait", source)
        self.assertIn("robotcar_pwm_servo_set_angle", source)
        self.assertIn("robotcar_pwm_servo_set_all", source)

    def test_io_wires_pwm_servo_callbacks_to_adapter(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn('"robotcar_pwm_servo.h"', source)
        self.assertIn("pwm_servo_ready", source)
        self.assertIn("robotcar_zephyr_pwm_servo_init() == 0", source)
        self.assertIn("robotcar_zephyr_pwm_servo_set_angle(index, angle)", source)
        self.assertIn("robotcar_zephyr_pwm_servo_set_all(angles)", source)
        self.assertIn(".set_pwm_servo = set_pwm_servo", source)
        self.assertIn(".set_pwm_servo_all = set_pwm_servo_all", source)

    def test_io_wires_ackerman_steering_to_pwm_servo_j1(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("ackerman_steering_angle", source)
        self.assertIn("set_ackerman_default_angle", source)
        self.assertIn("set_ackerman_steering", source)
        self.assertIn("ROBOTCAR_CAR_ACKERMAN", source)
        self.assertIn("robotcar_motion_compute_wheel_speeds", source)
        self.assertIn("robotcar_zephyr_pwm_servo_set_angle(0u, servo_angle)", source)
        self.assertIn(".set_ackerman_default_angle = set_ackerman_default_angle", source)
        self.assertIn(".set_ackerman_steering = set_ackerman_steering", source)

    def test_io_maps_car_run_to_motion_control(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("robotcar_motion_command_from_state", source)
        self.assertIn("set_motion(state, command, yaw_adjust)", source)
        self.assertNotIn('ARG_UNUSED(user);\n\tprintk("car run state=%u speed=%u yaw=%d', source)

    def test_tick_updates_encoder_and_speed_reports(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("robotcar_zephyr_encoder_sample", source)
        self.assertIn("robotcar_motion_encoder_offsets_to_speed", source)
        self.assertIn("robotcar_motion_estimate_odometry", source)
        self.assertIn("report_snapshot.encoder", source)

    def test_tick_runs_closed_loop_motion_control(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("motion_active", source)
        self.assertIn("robotcar_control_service_set_motion", source)
        self.assertIn("robotcar_control_service_update_from_encoders", source)
        self.assertIn("robotcar_motor_pwm_apply_dead_zone", source)

    def test_yaw_adjust_is_connected_to_control_service(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("yaw_adjust", source)
        self.assertIn("robotcar_control_service_set_yaw_adjust", source)
        self.assertIn("robotcar_control_service_update_yaw_adjust", source)
        self.assertIn("attitude.yaw_z10000", source)
        self.assertNotIn("ARG_UNUSED(yaw_adjust)", source)

    def test_tick_applies_motion_safety_watchdog(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("robotcar_motion_safety_arm", source)
        self.assertIn("robotcar_motion_safety_disarm", source)
        self.assertIn("robotcar_motion_safety_tick", source)
        self.assertIn("handle_motion_safety_event", source)

    def test_battery_adc_adapter_files_are_part_of_firmware_build(self):
        self.assertTrue(BATTERY_SOURCE.exists())
        self.assertTrue(BATTERY_HEADER.exists())
        self.assertIn("src/robotcar_battery_adc.c", CMAKE.read_text(encoding="utf-8"))

    def test_tick_updates_battery_voltage_and_stops_on_fault(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("robotcar_zephyr_battery_read_z10", source)
        self.assertIn("report_snapshot.speed.voltage_z10", source)
        self.assertIn("robotcar_battery_update", source)
        self.assertIn("ROBOTCAR_BATTERY_NORMAL", source)
        self.assertIn("stop_motors(state)", source)

    def test_battery_adapter_reads_adc_channel_and_uses_legacy_conversion(self):
        source = BATTERY_SOURCE.read_text(encoding="utf-8")

        self.assertIn("ADC_DT_SPEC_GET", source)
        self.assertIn("adc_channel_setup_dt", source)
        self.assertIn("adc_read_dt", source)
        self.assertIn("robotcar_battery_adc_raw_to_z10", source)

    def test_beep_adapter_files_are_part_of_firmware_build(self):
        cmake = CMAKE.read_text(encoding="utf-8")

        self.assertTrue(BEEP_SOURCE.exists())
        self.assertTrue(BEEP_HEADER.exists())
        self.assertIn("app/core/beep.c", cmake)
        self.assertIn("src/robotcar_beep.c", cmake)

    def test_beep_command_and_tick_drive_gpio_adapter(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("robotcar/beep.h", source)
        self.assertIn("robotcar_zephyr_beep_init", source)
        self.assertIn("robotcar_beep_set", source)
        self.assertIn("robotcar_beep_tick_10ms", source)
        self.assertIn("robotcar_zephyr_beep_set", source)
        self.assertIn("robotcar_beep_is_on", source)

    def test_button_adapter_files_are_part_of_firmware_build(self):
        cmake = CMAKE.read_text(encoding="utf-8")

        self.assertTrue(BUTTON_SOURCE.exists())
        self.assertTrue(BUTTON_HEADER.exists())
        self.assertIn("app/core/button.c", cmake)
        self.assertIn("src/robotcar_button.c", cmake)

    def test_tick_polls_key1_and_handles_button_events(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("robotcar/button.h", source)
        self.assertIn("robotcar_zephyr_button_init", source)
        self.assertIn("robotcar_zephyr_button_is_pressed", source)
        self.assertIn("robotcar_button_update", source)
        self.assertIn("ROBOTCAR_BUTTON_EVENT_SHORT_PRESS", source)
        self.assertIn("ROBOTCAR_BUTTON_EVENT_LONG_PRESS", source)
        self.assertIn("robotcar_beep_set(&state->beep, 50u)", source)
        self.assertIn("stop_motors(state)", source)

    def test_led_adapter_files_are_part_of_firmware_build(self):
        cmake = CMAKE.read_text(encoding="utf-8")

        self.assertTrue(LED_SOURCE.exists())
        self.assertTrue(LED_HEADER.exists())
        self.assertIn("app/core/status_led.c", cmake)
        self.assertIn("src/robotcar_led.c", cmake)

    def test_tick_drives_status_led_heartbeat(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("robotcar/status_led.h", source)
        self.assertIn("robotcar_led.h", source)
        self.assertIn("robotcar_zephyr_led_init", source)
        self.assertIn("robotcar_zephyr_led_set_status", source)
        self.assertIn("robotcar_zephyr_led_set_system", source)
        self.assertIn("robotcar_status_led_tick_100ms", source)
        self.assertIn("led_tick_divider", source)

    def test_rgb_strip_adapter_files_are_part_of_firmware_build(self):
        cmake = CMAKE.read_text(encoding="utf-8")

        self.assertTrue(RGB_STRIP_SOURCE.exists())
        self.assertTrue(RGB_STRIP_HEADER.exists())
        self.assertIn("src/robotcar_rgb_strip.c", cmake)

    def test_rgb_commands_and_effect_ticks_flush_led_strip(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("robotcar_rgb_strip.h", source)
        self.assertIn("rgb_strip_ready", source)
        self.assertIn("robotcar_rgb_strip_init", source)
        self.assertIn("robotcar_rgb_strip_update(&state->rgb)", source)
        self.assertIn("robotcar_rgb_tick(&io_state.rgb)", source)

    def test_oled_adapter_files_are_part_of_firmware_build(self):
        cmake = CMAKE.read_text(encoding="utf-8")

        self.assertTrue(OLED_SOURCE.exists())
        self.assertTrue(OLED_HEADER.exists())
        self.assertIn("app/core/oled.c", cmake)
        self.assertIn("src/robotcar_oled.c", cmake)

    def test_oled_flag_and_tick_drive_display_adapter(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("robotcar/oled.h", source)
        self.assertIn("robotcar_oled.h", source)
        self.assertIn("oled_ready", source)
        self.assertIn("robotcar_zephyr_oled_init", source)
        self.assertIn("robotcar_oled_set_flag", source)
        self.assertIn("robotcar_oled_tick_10ms", source)
        self.assertIn("ROBOTCAR_OLED_EVENT_CLEAR", source)
        self.assertIn("ROBOTCAR_OLED_EVENT_REFRESH", source)
        self.assertIn("robotcar_zephyr_oled_show_page", source)

    def test_icm20948_adapter_files_are_part_of_firmware_build(self):
        cmake = CMAKE.read_text(encoding="utf-8")

        self.assertTrue(ICM20948_SOURCE.exists())
        self.assertTrue(ICM20948_HEADER.exists())
        self.assertIn("app/core/imu.c", cmake)
        self.assertIn("src/robotcar_icm20948.c", cmake)

    def test_tick_samples_icm20948_into_report_snapshot(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("robotcar/imu.h", source)
        self.assertIn("robotcar_icm20948.h", source)
        self.assertIn("imu_ready", source)
        self.assertIn("robotcar_icm20948_init", source)
        self.assertIn("robotcar_icm20948_sample", source)
        self.assertIn("robotcar_imu_update_icm20948_snapshot", source)
        self.assertIn("robotcar_imu_clear_snapshot", source)

    def test_tick_updates_icm20948_attitude_snapshot(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("imu_attitude", source)
        self.assertIn("robotcar_imu_attitude_init", source)
        self.assertIn("robotcar_imu_update_icm20948_attitude", source)
        self.assertIn("report_snapshot.attitude", source)

    def test_clear_yaw_resets_imu_attitude_estimator(self):
        source = SOURCE.read_text(encoding="utf-8")
        match = re.search(r"static void clear_yaw\(.*?^}", source, re.S | re.M)

        self.assertIsNotNone(match)
        body = match.group(0)
        self.assertIn("robotcar_imu_attitude_init(&state->imu_attitude)", body)
        self.assertIn("report_snapshot.attitude", body)

    def test_main_receives_can_frames_through_message_queue(self):
        main = MAIN.read_text(encoding="utf-8")

        self.assertIn("<zephyr/drivers/can.h>", main)
        self.assertIn("DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus))", main)
        self.assertIn("K_MSGQ_DEFINE(can_rx_queue", main)
        self.assertIn("can_add_rx_filter_msgq", main)
        self.assertIn("can_start(can_dev)", main)
        self.assertIn("robotcar_protocol_parse_can(frame.data, &command)", main)
        self.assertIn("robotcar_command_service_handle_frame(&command_service, &command)", main)
        self.assertIn("process_can_frames()", main)

    def test_main_receives_sbus_bytes_from_uart2_and_dispatches_motion(self):
        main = MAIN.read_text(encoding="utf-8")

        self.assertIn('"robotcar/sbus.h"', main)
        self.assertIn("DT_ALIAS(sbus_uart)", main)
        self.assertIn("static struct robotcar_sbus_parser sbus_parser", main)
        self.assertIn("K_MSGQ_DEFINE(sbus_uart_rx_queue", main)
        self.assertIn("uart_irq_callback_user_data_set(sbus_uart, sbus_uart_isr, NULL)", main)
        self.assertIn("robotcar_sbus_parser_init(&sbus_parser)", main)
        self.assertIn("robotcar_sbus_parse_byte(&sbus_parser, byte, &sbus_frame)", main)
        self.assertRegex(
            main,
            r"robotcar_sbus_to_motion\(\s*command_service\.settings\.car_type,\s*"
            r"&sbus_frame,\s*&command\)",
        )
        self.assertIn("ROBOTCAR_FUNC_MOTION", main)
        self.assertIn("robotcar_command_service_handle_frame(&command_service, &motion_frame)", main)
        self.assertIn("process_sbus_uart()", main)

    def test_can_rx_beep_is_handled_in_io_layer(self):
        header = HEADER.read_text(encoding="utf-8")
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("void robotcar_zephyr_io_notify_can_rx(void);", header)
        self.assertIn("robotcar_zephyr_io_notify_can_rx", source)
        self.assertIn("state->can_rx_beep", source)
        self.assertIn("robotcar_beep_set(&state->beep, 50u)", source)


if __name__ == "__main__":
    unittest.main()
