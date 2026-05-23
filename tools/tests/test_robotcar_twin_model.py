import math
import unittest

from tools.robotcar_twin_model import (
    RobotCarTwin,
    TwinCommand,
    TwinPose,
    format_twin_csv_header,
    format_twin_csv_row,
)


class RobotCarTwinModelTest(unittest.TestCase):
    def test_speed_reply_integrates_pose_in_world_frame(self):
        twin = RobotCarTwin(speed_scale=0.001)
        twin.apply_reply({"name": "attitude", "yaw": math.pi / 2})
        twin.apply_reply(
            {"name": "speed", "vx": 100, "vy": 0, "vz": 0, "voltage_z10": 118},
            dt_s=1.0,
        )

        self.assertAlmostEqual(twin.pose.x_m, 0.0, places=6)
        self.assertAlmostEqual(twin.pose.y_m, 0.1, places=6)
        self.assertAlmostEqual(twin.pose.yaw_rad, math.pi / 2, places=6)
        self.assertEqual(twin.telemetry.voltage_v, 11.8)
        self.assertEqual(twin.trail[-1], twin.pose)

    def test_speed_reply_uses_vz_when_attitude_is_missing(self):
        twin = RobotCarTwin(speed_scale=0.001, yaw_rate_scale=0.001)
        twin.apply_reply({"name": "speed", "vx": 0, "vy": 0, "vz": 100}, dt_s=2.0)

        self.assertAlmostEqual(twin.pose.yaw_rad, 0.2, places=6)

    def test_state_replies_update_telemetry_snapshot(self):
        twin = RobotCarTwin()

        twin.apply_reply({"name": "motor_pwm", "pwm": [1, 2, 3, 4]})
        twin.apply_reply({"name": "encoder", "counts": [10, 11, 12, 13]})
        twin.apply_reply({"name": "attitude", "roll": 0.1, "pitch": -0.2, "yaw": 0.3})

        self.assertEqual(twin.telemetry.motor_pwm, [1, 2, 3, 4])
        self.assertEqual(twin.telemetry.encoder_counts, [10, 11, 12, 13])
        self.assertAlmostEqual(twin.telemetry.roll_rad, 0.1)
        self.assertAlmostEqual(twin.pose.yaw_rad, 0.3)

    def test_command_mirror_records_motion_and_car_run(self):
        twin = RobotCarTwin()

        twin.set_motion_command(100, 0, 0, yaw_adjust=True)
        self.assertEqual(
            twin.command,
            TwinCommand(mode="motion", vx=100, vy=0, vz=0, yaw_adjust=True),
        )

        twin.set_car_run_command("spin-left", 20, yaw_adjust=False)
        self.assertEqual(twin.command.mode, "car-run")
        self.assertEqual(twin.command.state, "spin-left")
        self.assertEqual(twin.command.speed, 20)

    def test_reset_pose_clears_trail_and_keeps_latest_telemetry(self):
        twin = RobotCarTwin(speed_scale=0.001)
        twin.apply_reply({"name": "speed", "vx": 100, "vy": 0, "vz": 0}, dt_s=1.0)
        twin.apply_reply({"name": "motor_pwm", "pwm": [1, 2, 3, 4]})

        twin.reset_pose()

        self.assertEqual(twin.pose, TwinPose())
        self.assertEqual(twin.trail, [TwinPose()])
        self.assertEqual(twin.telemetry.motor_pwm, [1, 2, 3, 4])

    def test_csv_helpers_output_stable_columns(self):
        twin = RobotCarTwin()
        twin.apply_reply({"name": "speed", "vx": 10, "vy": 0, "vz": -1, "voltage_z10": 118})
        twin.apply_reply({"name": "motor_pwm", "pwm": [1, 2, 3, 4]})
        twin.set_motion_command(10, 0, -1, yaw_adjust=True)

        self.assertEqual(
            format_twin_csv_header(),
            "t_s,x_m,y_m,yaw_rad,vx,vy,vz,voltage_v,m1,m2,m3,m4,command_mode,command_value,yaw_adjust",
        )
        self.assertEqual(
            format_twin_csv_row(0.25, twin),
            "0.250,0.0000,0.0000,0.0000,10,0,-1,11.8,1,2,3,4,motion,10/0/-1,1",
        )


if __name__ == "__main__":
    unittest.main()
