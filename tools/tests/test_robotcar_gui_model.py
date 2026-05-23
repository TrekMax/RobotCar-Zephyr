import unittest

from tools.robotcar_host import (
    FUNC_AUTO_REPORT,
    FUNC_MOTOR,
    FUNC_REPORT_ENCODER,
    FUNC_REPORT_IMU_ATT,
    FUNC_REPORT_SPEED,
    FUNC_RESET_STATE,
    FUNC_CAR_TYPE,
    FUNC_SET_MOTOR_PID,
    FUNC_SET_YAW_PID,
    FUNC_VERSION,
    SAVE_VERIFY,
    checksum,
)
from tools.robotcar_gui_model import (
    GuiInputError,
    GuiStatus,
    build_gui_car_run,
    build_gui_motion,
    build_gui_stop,
    format_status_value,
    poll_plan,
)


class RobotCarGuiModelTest(unittest.TestCase):
    def test_motion_builder_validates_gui_speed_range(self):
        frame = build_gui_motion(100, 0, -50, yaw_adjust=True)

        self.assertEqual(frame[3], 0x12)
        self.assertEqual(frame[4], 0x80)
        self.assertEqual(frame[5:7], (100).to_bytes(2, "little", signed=True))
        self.assertEqual(frame[9:11], (-50).to_bytes(2, "little", signed=True))

        with self.assertRaises(GuiInputError):
            build_gui_motion(1201, 0, 0)

    def test_car_run_builder_rejects_unsafe_gui_speed(self):
        frame = build_gui_car_run("run", 20, yaw_adjust=True)

        self.assertEqual(frame[3], 0x11)
        self.assertEqual(frame[4], 0x80)
        self.assertEqual(frame[5], 1)

        with self.assertRaises(GuiInputError):
            build_gui_car_run("run", 501)

    def test_stop_builder_uses_reset_state_command(self):
        frame = build_gui_stop()

        self.assertEqual(frame[3], FUNC_RESET_STATE)
        self.assertEqual(frame[4], SAVE_VERIFY)
        self.assertEqual(frame[-1], checksum(frame[2:-1]))

    def test_poll_plan_keeps_status_requests_stable(self):
        plan = poll_plan()

        self.assertEqual(
            [(item.label, item.request_function, item.expected_function) for item in plan],
            [
                ("version", FUNC_VERSION, FUNC_VERSION),
                ("speed", FUNC_AUTO_REPORT, FUNC_REPORT_SPEED),
                ("motor", FUNC_MOTOR, FUNC_MOTOR),
                ("encoder", FUNC_REPORT_ENCODER, FUNC_REPORT_ENCODER),
                ("attitude", FUNC_REPORT_IMU_ATT, FUNC_REPORT_IMU_ATT),
                ("car_type", FUNC_CAR_TYPE, FUNC_CAR_TYPE),
                ("motor_pid", FUNC_SET_MOTOR_PID, FUNC_SET_MOTOR_PID),
                ("yaw_pid", FUNC_SET_YAW_PID, FUNC_SET_YAW_PID),
            ],
        )

    def test_status_update_and_formatting(self):
        status = GuiStatus()
        status.update({"name": "version", "major": 3, "minor": 5})
        status.update({"name": "speed", "vx": 10, "vy": 0, "vz": -1, "voltage_z10": 118})
        status.update({"name": "attitude", "roll": 0.1, "pitch": -0.2, "yaw": 0.3})
        status.update({"name": "car_type", "car_type": 6})

        self.assertEqual(status.version, "V3.5")
        self.assertEqual(status.speed, "Vx 10  Vy 0  Vz -1  11.8 V")
        self.assertEqual(status.attitude, "roll 0.1000  pitch -0.2000  yaw 0.3000")
        self.assertEqual(status.car_type, "6")
        self.assertEqual(format_status_value({"name": "motor_pwm", "pwm": [1, 2, 3, 4]}), "1, 2, 3, 4")


if __name__ == "__main__":
    unittest.main()
