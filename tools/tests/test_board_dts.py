import re
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
BOARD_DTS = (
    ROOT
    / "boards"
    / "robotcar"
    / "robotcar_stm32f103rc"
    / "robotcar_stm32f103rc.dts"
)


class BoardDevicetreeTest(unittest.TestCase):
    def test_tim8_declares_timer_clock_source(self):
        text = BOARD_DTS.read_text(encoding="utf-8")
        match = re.search(r"&timers8\s*\{(?P<body>.*?)\n\};", text, re.S)

        self.assertIsNotNone(match)
        self.assertIn("STM32_SRC_TIMPCLK2", match.group("body"))


if __name__ == "__main__":
    unittest.main()
