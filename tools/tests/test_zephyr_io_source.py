import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "src" / "robotcar_zephyr_io.c"
HEADER = ROOT / "src" / "robotcar_zephyr_io.h"
MAIN = ROOT / "src" / "main.c"


class ZephyrIoSourceTest(unittest.TestCase):
    def test_tick_receives_settings_from_command_service(self):
        header = HEADER.read_text(encoding="utf-8")
        main = MAIN.read_text(encoding="utf-8")

        self.assertIn(
            "void robotcar_zephyr_io_tick_10ms(const struct robotcar_settings *settings);",
            header,
        )
        self.assertIn("robotcar_zephyr_io_tick_10ms(&command_service.settings)", main)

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

    def test_tick_applies_motion_safety_watchdog(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("robotcar_motion_safety_arm", source)
        self.assertIn("robotcar_motion_safety_disarm", source)
        self.assertIn("robotcar_motion_safety_tick", source)
        self.assertIn("handle_motion_safety_event", source)


if __name__ == "__main__":
    unittest.main()
