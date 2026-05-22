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


if __name__ == "__main__":
    unittest.main()
