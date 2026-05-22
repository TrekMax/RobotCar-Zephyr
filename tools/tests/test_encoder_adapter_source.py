import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "src" / "robotcar_encoder.c"
HEADER = ROOT / "src" / "robotcar_encoder.h"
CMAKE = ROOT / "CMakeLists.txt"


class EncoderAdapterSourceTest(unittest.TestCase):
    def test_encoder_adapter_files_are_part_of_firmware_build(self):
        self.assertTrue(SOURCE.exists())
        self.assertTrue(HEADER.exists())
        self.assertIn("src/robotcar_encoder.c", CMAKE.read_text(encoding="utf-8"))

    def test_encoder_adapter_reads_all_motor_aliases(self):
        text = SOURCE.read_text(encoding="utf-8")

        for alias in ("encoder_m1", "encoder_m2", "encoder_m3", "encoder_m4"):
            self.assertIn(f"DT_ALIAS({alias})", text)

    def test_encoder_adapter_uses_qdec_sensor_count_channel(self):
        text = SOURCE.read_text(encoding="utf-8")

        self.assertIn("sensor_sample_fetch", text)
        self.assertIn("sensor_channel_get", text)
        self.assertIn("SENSOR_CHAN_ENCODER_COUNT", text)
        self.assertIn("robotcar_encoder_update", text)


if __name__ == "__main__":
    unittest.main()
