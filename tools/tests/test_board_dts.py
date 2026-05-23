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
PRJ_CONF = ROOT / "prj.conf"


class BoardDevicetreeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.text = BOARD_DTS.read_text(encoding="utf-8")

    def _overlay_node_body(self, node_name):
        match = re.search(rf"^&{node_name}\s*\{{(?P<body>.*?)^}};", self.text, re.S | re.M)
        self.assertIsNotNone(match, f"missing &{node_name} overlay")
        return match.group("body")

    def test_tim8_declares_timer_clock_source(self):
        match = re.search(r"&timers8\s*\{(?P<body>.*?)\n\};", self.text, re.S)

        self.assertIsNotNone(match)
        self.assertIn("STM32_SRC_TIMPCLK2", match.group("body"))

    def test_jtag_is_disabled_to_release_tim2_encoder_pins(self):
        pinctrl_body = self._overlay_node_body("pinctrl")

        self.assertIn('swj-cfg = "jtag-disable";', pinctrl_body)

    def test_key1_uses_pd2_active_low_pullup(self):
        key_match = re.search(r"key1:\s*key1\s*\{(?P<body>.*?)\n\t};", self.text, re.S)
        self.assertIsNotNone(key_match)
        self.assertIn(
            "gpios = <&gpiod 2 (GPIO_ACTIVE_LOW | GPIO_PULL_UP)>;",
            key_match.group("body"),
        )

    def test_encoder_aliases_match_motor_order(self):
        aliases_body = re.search(r"aliases\s*\{(?P<body>.*?)\n\t};", self.text, re.S)
        self.assertIsNotNone(aliases_body)

        expected_aliases = {
            "encoder-m1": "qdec2",
            "encoder-m2": "qdec4",
            "encoder-m3": "qdec5",
            "encoder-m4": "qdec3",
        }
        for alias, label in expected_aliases.items():
            self.assertRegex(aliases_body.group("body"), rf"{alias}\s*=\s*&{label};")

    def test_four_quadrature_decoders_are_enabled(self):
        expected_decoders = {
            "timers2": ("qdec2", "tim2_ch1_remap1_pwm_in_pa15", "tim2_ch2_remap1_pwm_in_pb3"),
            "timers4": ("qdec4", "tim4_ch1_pwm_in_pb6", "tim4_ch2_pwm_in_pb7"),
            "timers5": ("qdec5", "tim5_ch1_pwm_in_pa0", "tim5_ch2_pwm_in_pa1"),
            "timers3": ("qdec3", "tim3_ch1_pwm_in_pa6", "tim3_ch2_pwm_in_pa7"),
        }
        for timer, (decoder, pin_a, pin_b) in expected_decoders.items():
            timer_body = self._overlay_node_body(timer)
            match = re.search(rf"{decoder}:\s*qdec\s*\{{(?P<body>.*?)\n\t}};", timer_body, re.S)

            self.assertIsNotNone(match, f"missing {decoder} in &{timer}")
            decoder_body = match.group("body")
            self.assertIn('status = "okay";', timer_body)
            self.assertIn('status = "okay";', decoder_body)
            self.assertIn("st,encoder-mode = <3>;", decoder_body)
            self.assertIn("st,input-filter-level = <FDIV16_N5>;", decoder_body)
            self.assertIn("st,counts-per-revolution = <1040>;", decoder_body)
            self.assertIn(pin_a, decoder_body)
            self.assertIn(pin_b, decoder_body)

    def test_battery_adc_uses_pc4_adc1_channel14(self):
        aliases_body = re.search(r"aliases\s*\{(?P<body>.*?)\n\t};", self.text, re.S)
        self.assertIsNotNone(aliases_body)
        self.assertRegex(aliases_body.group("body"), r"battery-adc\s*=\s*&battery_adc;")
        self.assertIsNotNone(
            re.search(r"battery_adc:\s*battery-adc\s*\{(?P<body>.*?)\n\t};", self.text, re.S)
        )
        self.assertIn("io-channels = <&adc1 14>;", self.text)
        adc1_body = self._overlay_node_body("adc1")
        self.assertIn("adc1_in14_pc4", adc1_body)
        self.assertIn(
            "zephyr,acquisition-time = <ADC_ACQ_TIME(ADC_ACQ_TIME_TICKS, 240)>;",
            adc1_body,
        )

    def test_adc_driver_is_enabled(self):
        self.assertIn("CONFIG_ADC=y", PRJ_CONF.read_text(encoding="utf-8"))

    def test_beeper_uses_pc5_active_high_gpio(self):
        aliases_body = re.search(r"aliases\s*\{(?P<body>.*?)\n\t};", self.text, re.S)
        self.assertIsNotNone(aliases_body)
        self.assertRegex(aliases_body.group("body"), r"beeper\s*=\s*&beeper;")

        match = re.search(r"beeper:\s*beeper\s*\{(?P<body>.*?)\n\t\t};", self.text, re.S)
        self.assertIsNotNone(match, "missing beeper GPIO node")
        self.assertIn("gpios = <&gpioc 5 GPIO_ACTIVE_HIGH>;", match.group("body"))

    def test_pwm_servo_outputs_use_pc3_to_pc0(self):
        aliases_body = re.search(r"aliases\s*\{(?P<body>.*?)\n\t};", self.text, re.S)
        self.assertIsNotNone(aliases_body)

        expected = {
            "pwm-servo1": ("pwm_servo1", 3),
            "pwm-servo2": ("pwm_servo2", 2),
            "pwm-servo3": ("pwm_servo3", 1),
            "pwm-servo4": ("pwm_servo4", 0),
        }
        for alias, (label, pin) in expected.items():
            self.assertRegex(aliases_body.group("body"), rf"{alias}\s*=\s*&{label};")
            match = re.search(rf"{label}:\s*pwm-servo[1-4]\s*\{{(?P<body>.*?)\n\t\t}};", self.text, re.S)
            self.assertIsNotNone(match, f"missing {label} node")
            self.assertIn(
                f"gpios = <&gpioc {pin} GPIO_ACTIVE_HIGH>;",
                match.group("body"),
            )

    def test_status_leds_use_legacy_active_high_gpios(self):
        aliases_body = re.search(r"aliases\s*\{(?P<body>.*?)\n\t};", self.text, re.S)
        self.assertIsNotNone(aliases_body)
        self.assertRegex(aliases_body.group("body"), r"led0\s*=\s*&status_led;")
        self.assertRegex(aliases_body.group("body"), r"led1\s*=\s*&system_led;")

        status_match = re.search(
            r"status_led:\s*status_led\s*\{(?P<body>.*?)\n\t\t};",
            self.text,
            re.S,
        )
        system_match = re.search(
            r"system_led:\s*system_led\s*\{(?P<body>.*?)\n\t\t};",
            self.text,
            re.S,
        )
        self.assertIsNotNone(status_match, "missing status LED node")
        self.assertIsNotNone(system_match, "missing system LED node")
        self.assertIn("gpios = <&gpioc 13 GPIO_ACTIVE_HIGH>;", status_match.group("body"))
        self.assertIn("gpios = <&gpioa 12 GPIO_ACTIVE_HIGH>;", system_match.group("body"))

    def test_rgb_strip_uses_spi3_pb5_ws2812_binding(self):
        aliases_body = re.search(r"aliases\s*\{(?P<body>.*?)\n\t};", self.text, re.S)
        self.assertIsNotNone(aliases_body)
        self.assertRegex(aliases_body.group("body"), r"rgb-strip\s*=\s*&rgb_strip;")

        spi3_body = self._overlay_node_body("spi3")
        self.assertIn("spi3_mosi_master_pb5", spi3_body)
        self.assertIn('status = "okay";', spi3_body)

        match = re.search(r"rgb_strip:\s*ws2812@0\s*\{(?P<body>.*?)\n\t};", spi3_body, re.S)
        self.assertIsNotNone(match, "missing rgb_strip WS2812 SPI node")
        node_body = match.group("body")
        self.assertIn('compatible = "worldsemi,ws2812-spi";', node_body)
        self.assertIn("chain-length = <14>;", node_body)
        self.assertIn("spi-max-frequency = <4500000>;", node_body)
        self.assertIn("spi-one-frame = <0xf8>;", node_body)
        self.assertIn("spi-zero-frame = <0x80>;", node_body)
        self.assertIn(
            "color-mapping = <LED_COLOR_ID_GREEN LED_COLOR_ID_RED LED_COLOR_ID_BLUE>;",
            node_body,
        )

    def test_rgb_strip_driver_is_enabled(self):
        prj_conf = PRJ_CONF.read_text(encoding="utf-8")

        self.assertIn("CONFIG_SPI=y", prj_conf)
        self.assertIn("CONFIG_LED_STRIP=y", prj_conf)
        self.assertIn("CONFIG_WS2812_STRIP_SPI=y", prj_conf)

    def test_icm20948_uses_spi2_pb12_cs(self):
        aliases_body = re.search(r"aliases\s*\{(?P<body>.*?)\n\t};", self.text, re.S)
        self.assertIsNotNone(aliases_body)
        self.assertRegex(aliases_body.group("body"), r"imu-spi\s*=\s*&icm20948;")

        spi2_body = self._overlay_node_body("spi2")
        self.assertIn("spi2_sck_master_pb13", spi2_body)
        self.assertIn("spi2_miso_master_pb14", spi2_body)
        self.assertIn("spi2_mosi_master_pb15", spi2_body)
        self.assertNotIn("spi2_nss_master_pb12", spi2_body)
        self.assertIn("cs-gpios = <&gpiob 12 GPIO_ACTIVE_LOW>;", spi2_body)
        self.assertIn('status = "okay";', spi2_body)

        match = re.search(r"icm20948:\s*icm20948@0\s*\{(?P<body>.*?)\n\t};", spi2_body, re.S)
        self.assertIsNotNone(match, "missing ICM20948 SPI node")
        node_body = match.group("body")
        self.assertIn('compatible = "invensense,icm20948";', node_body)
        self.assertIn("reg = <0>;", node_body)
        self.assertIn("spi-max-frequency = <281250>;", node_body)

    def test_oled_uses_i2c2_ssd1306_128x32(self):
        chosen_body = re.search(r"chosen\s*\{(?P<body>.*?)\n\t};", self.text, re.S)
        self.assertIsNotNone(chosen_body)
        self.assertRegex(chosen_body.group("body"), r"zephyr,display\s*=\s*&oled;")

        i2c2_body = self._overlay_node_body("i2c2")
        self.assertIn("i2c2_scl_pb10", i2c2_body)
        self.assertIn("i2c2_sda_pb11", i2c2_body)
        self.assertIn('status = "okay";', i2c2_body)

        match = re.search(r"oled:\s*ssd1306@3c\s*\{(?P<body>.*?)\n\t};", i2c2_body, re.S)
        self.assertIsNotNone(match, "missing OLED SSD1306 node")
        node_body = match.group("body")
        self.assertIn('compatible = "solomon,ssd1306";', node_body)
        self.assertIn("reg = <0x3c>;", node_body)
        self.assertIn("width = <128>;", node_body)
        self.assertIn("height = <32>;", node_body)
        self.assertIn("multiplex-ratio = <31>;", node_body)
        self.assertIn("segment-remap;", node_body)
        self.assertIn("com-invdir;", node_body)
        self.assertIn("com-sequential;", node_body)

    def test_oled_display_driver_is_enabled(self):
        prj_conf = PRJ_CONF.read_text(encoding="utf-8")

        self.assertIn("CONFIG_I2C=y", prj_conf)
        self.assertIn("CONFIG_DISPLAY=y", prj_conf)
        self.assertIn("CONFIG_SSD1306=y", prj_conf)
        self.assertIn("CONFIG_CHARACTER_FRAMEBUFFER=y", prj_conf)
        self.assertIn("CONFIG_HEAP_MEM_POOL_SIZE=1024", prj_conf)

    def test_flash_tail_is_reserved_for_nvs_settings(self):
        chosen_body = re.search(r"chosen\s*\{(?P<body>.*?)\n\t};", self.text, re.S)
        self.assertIsNotNone(chosen_body)

        self.assertIn("zephyr,code-partition = &code_partition;", chosen_body.group("body"))
        self.assertIn("&flash0 {", self.text)
        self.assertIn('compatible = "fixed-partitions";', self.text)
        self.assertIn("code_partition: partition@0", self.text)
        self.assertIn('label = "image-0";', self.text)
        self.assertIn("reg = <0x00000000 0x0003e800>;", self.text)
        self.assertIn("storage_partition: partition@3e800", self.text)
        self.assertIn('label = "storage";', self.text)
        self.assertIn("reg = <0x0003e800 0x00001800>;", self.text)

    def test_nvs_flash_driver_options_are_enabled(self):
        prj_conf = PRJ_CONF.read_text(encoding="utf-8")

        self.assertIn("CONFIG_FLASH=y", prj_conf)
        self.assertIn("CONFIG_FLASH_MAP=y", prj_conf)
        self.assertIn("CONFIG_NVS=y", prj_conf)
        self.assertIn("CONFIG_USE_DT_CODE_PARTITION=y", prj_conf)

    def test_can1_uses_legacy_remap_pins_and_1mbps(self):
        chosen_body = re.search(r"chosen\s*\{(?P<body>.*?)\n\t};", self.text, re.S)
        self.assertIsNotNone(chosen_body)
        self.assertIn("zephyr,canbus = &can1;", chosen_body.group("body"))

        can1_body = self._overlay_node_body("can1")
        self.assertIn("can_rx_remap1_pb8", can1_body)
        self.assertIn("can_tx_remap1_pb9", can1_body)
        self.assertIn("bitrate = <1000000>;", can1_body)
        self.assertIn("sample-point = <778>;", can1_body)
        self.assertIn('status = "okay";', can1_body)

    def test_sbus_uart_uses_legacy_usart2_100k_8e2(self):
        aliases_body = re.search(r"aliases\s*\{(?P<body>.*?)\n\t};", self.text, re.S)
        self.assertIsNotNone(aliases_body)
        self.assertRegex(aliases_body.group("body"), r"sbus-uart\s*=\s*&usart2;")

        usart2_body = self._overlay_node_body("usart2")
        self.assertIn("usart2_tx_pa2", usart2_body)
        self.assertIn("usart2_rx_pa3", usart2_body)
        self.assertIn("current-speed = <100000>;", usart2_body)
        self.assertIn("data-bits = <8>;", usart2_body)
        self.assertIn('parity = "even";', usart2_body)
        self.assertIn('stop-bits = "2";', usart2_body)
        self.assertIn('status = "okay";', usart2_body)

    def test_can_driver_options_are_enabled(self):
        prj_conf = PRJ_CONF.read_text(encoding="utf-8")

        self.assertIn("CONFIG_CAN=y", prj_conf)
        self.assertIn("CONFIG_CAN_STM32_BXCAN=y", prj_conf)


if __name__ == "__main__":
    unittest.main()
