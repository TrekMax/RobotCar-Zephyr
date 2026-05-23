import unittest

from tools.robotcar_host import (
    FUNC_AUTO_REPORT,
    FUNC_AKM_DEF_ANGLE,
    FUNC_AKM_STEER_ANGLE,
    FUNC_CAR_RUN,
    FUNC_MOTOR,
    FUNC_MOTION,
    FUNC_OLED_FLAG,
    FUNC_PWM_SERVO,
    FUNC_PWM_SERVO_ALL,
    FUNC_RGB,
    FUNC_RGB_EFFECT,
    FUNC_REPORT_ENCODER,
    FUNC_REPORT_ICM_RAW,
    FUNC_REPORT_IMU_ATT,
    FUNC_REPORT_SPEED,
    FUNC_REQUEST_DATA,
    FUNC_RESET_FLASH,
    FUNC_SET_MOTOR_PID,
    FUNC_SET_YAW_PID,
    FUNC_TEST_CLEAR_YAW,
    FUNC_VERSION,
    PTO_DEVICE_ID,
    PTO_HEAD,
    PTO_REPLY_ID,
    FrameParser,
    ProtocolError,
    build_ackerman_default,
    build_ackerman_steer,
    build_car_run,
    build_clear_yaw,
    build_motion,
    build_oled_flag,
    build_pid,
    build_pwm_servo,
    build_pwm_servo_all,
    build_reset_flash,
    build_rgb,
    build_rgb_effect,
    build_parser,
    checksum,
    decode_reply,
    format_trace_row,
    pack_frame,
    reply_matches,
)


class RobotCarHostProtocolTest(unittest.TestCase):
    def test_pack_frame_uses_legacy_serial_format(self):
        frame = pack_frame(FUNC_REQUEST_DATA, bytes([FUNC_VERSION, 0]))

        self.assertEqual(frame[0], PTO_HEAD)
        self.assertEqual(frame[1], PTO_DEVICE_ID)
        self.assertEqual(frame[2], 5)
        self.assertEqual(frame[3], FUNC_REQUEST_DATA)
        self.assertEqual(frame[4:6], bytes([FUNC_VERSION, 0]))
        self.assertEqual(frame[-1], checksum(frame[2:-1]))

    def test_build_motion_packs_signed_little_endian_values(self):
        frame = build_motion(100, -200, 300, yaw_adjust=True)

        self.assertEqual(frame[3], FUNC_MOTION)
        self.assertEqual(frame[4], 0x80)
        self.assertEqual(frame[5:7], (100).to_bytes(2, "little", signed=True))
        self.assertEqual(frame[7:9], (-200).to_bytes(2, "little", signed=True))
        self.assertEqual(frame[9:11], (300).to_bytes(2, "little", signed=True))

    def test_build_pid_packs_scaled_little_endian_gains(self):
        frame = build_pid(FUNC_SET_MOTOR_PID, kp=0.8, ki=0.02, kd=0.1)

        self.assertEqual(frame[3], FUNC_SET_MOTOR_PID)
        self.assertEqual(frame[4:6], (800).to_bytes(2, "little"))
        self.assertEqual(frame[6:8], (20).to_bytes(2, "little"))
        self.assertEqual(frame[8:10], (100).to_bytes(2, "little"))
        self.assertEqual(frame[10], 0)

    def test_build_pid_can_request_persistent_save(self):
        frame = build_pid(FUNC_SET_YAW_PID, kp=0.4, ki=0.0, kd=0.1, save=True)

        self.assertEqual(frame[3], FUNC_SET_YAW_PID)
        self.assertEqual(frame[10], 0x5F)

    def test_build_pid_rejects_invalid_gains(self):
        with self.assertRaises(ProtocolError):
            build_pid(FUNC_SET_MOTOR_PID, kp=-0.1, ki=0.0, kd=0.0)

        with self.assertRaises(ProtocolError):
            build_pid(FUNC_SET_MOTOR_PID, kp=0.0, ki=11.0, kd=0.0)

    def test_build_rgb_packs_index_and_color_bytes(self):
        frame = build_rgb(0xFF, red=10, green=20, blue=30)

        self.assertEqual(frame[3], FUNC_RGB)
        self.assertEqual(frame[4:8], bytes([0xFF, 10, 20, 30]))

    def test_build_rgb_effect_packs_effect_speed_and_color(self):
        frame = build_rgb_effect(effect=3, speed=5, color=1)

        self.assertEqual(frame[3], FUNC_RGB_EFFECT)
        self.assertEqual(frame[4:7], bytes([3, 5, 1]))

    def test_build_rgb_rejects_invalid_values(self):
        with self.assertRaises(ProtocolError):
            build_rgb(14, red=0, green=0, blue=0)
        with self.assertRaises(ProtocolError):
            build_rgb(0, red=256, green=0, blue=0)
        with self.assertRaises(ProtocolError):
            build_rgb_effect(effect=7, speed=5, color=0)
        with self.assertRaises(ProtocolError):
            build_rgb_effect(effect=1, speed=0, color=0)

    def test_build_oled_flag_packs_display_page(self):
        frame = build_oled_flag(2)

        self.assertEqual(frame[3], FUNC_OLED_FLAG)
        self.assertEqual(frame[4:5], bytes([2]))

    def test_build_oled_flag_rejects_invalid_page(self):
        with self.assertRaises(ProtocolError):
            build_oled_flag(5)

    def test_build_pwm_servo_packs_channel_and_angle(self):
        frame = build_pwm_servo(2, 45)

        self.assertEqual(frame[3], FUNC_PWM_SERVO)
        self.assertEqual(frame[4:6], bytes([2, 45]))

    def test_build_pwm_servo_all_packs_four_angles(self):
        frame = build_pwm_servo_all([0, 45, 90, 180])

        self.assertEqual(frame[3], FUNC_PWM_SERVO_ALL)
        self.assertEqual(frame[4:8], bytes([0, 45, 90, 180]))

    def test_build_pwm_servo_rejects_invalid_values(self):
        with self.assertRaises(ProtocolError):
            build_pwm_servo(0, 90)
        with self.assertRaises(ProtocolError):
            build_pwm_servo(5, 90)
        with self.assertRaises(ProtocolError):
            build_pwm_servo(1, 181)
        with self.assertRaises(ProtocolError):
            build_pwm_servo_all([0, 90, 180])

    def test_build_ackerman_commands_pack_legacy_payloads(self):
        default_angle = build_ackerman_default(100, save=True)
        steer_only = build_ackerman_steer(-30, with_car=False)
        steer_with_car = build_ackerman_steer(25, with_car=True)

        self.assertEqual(default_angle[3], FUNC_AKM_DEF_ANGLE)
        self.assertEqual(default_angle[4:7], bytes([1, 100, 0x5F]))
        self.assertEqual(steer_only[3], FUNC_AKM_STEER_ANGLE)
        self.assertEqual(steer_only[4:6], bytes([1, 0xE2]))
        self.assertEqual(steer_with_car[4:6], bytes([0x81, 25]))

    def test_build_ackerman_commands_reject_invalid_values(self):
        with self.assertRaises(ProtocolError):
            build_ackerman_default(181)
        with self.assertRaises(ProtocolError):
            build_ackerman_steer(-46)
        with self.assertRaises(ProtocolError):
            build_ackerman_steer(46)

    def test_build_car_run_packs_legacy_state_speed(self):
        frame = build_car_run("run", 123, yaw_adjust=True)

        self.assertEqual(frame[3], FUNC_CAR_RUN)
        self.assertEqual(frame[4], 0x80)
        self.assertEqual(frame[5], 1)
        self.assertEqual(frame[6:8], (123).to_bytes(2, "little"))

    def test_build_car_run_rejects_invalid_values(self):
        with self.assertRaises(ProtocolError):
            build_car_run("invalid", 10)
        with self.assertRaises(ProtocolError):
            build_car_run("run", -1)
        with self.assertRaises(ProtocolError):
            build_car_run("run", 0x10000)

    def test_build_clear_yaw_packs_legacy_command(self):
        frame = build_clear_yaw()

        self.assertEqual(frame[3], FUNC_TEST_CLEAR_YAW)
        self.assertEqual(frame[4:5], bytes([1]))

    def test_build_reset_flash_packs_verified_maintenance_command(self):
        frame = build_reset_flash()

        self.assertEqual(frame[3], FUNC_RESET_FLASH)
        self.assertEqual(frame[4:5], bytes([0x5F]))

    def test_parser_handles_noise_and_fragmented_reply(self):
        reply = bytes([0xFF, PTO_REPLY_ID, 0x05, FUNC_VERSION, 0x03, 0x05])
        reply += bytes([checksum(reply[2:])])
        parser = FrameParser()

        self.assertEqual(parser.feed(b"\x00\x55" + reply[:3]), [])
        frames = parser.feed(reply[3:])

        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0]["function"], FUNC_VERSION)
        self.assertEqual(frames[0]["payload"], bytes([0x03, 0x05]))

    def test_parser_drops_bad_checksum(self):
        parser = FrameParser()
        bad = bytes([0xFF, PTO_REPLY_ID, 0x05, FUNC_VERSION, 0x03, 0x05, 0x00])

        self.assertEqual(parser.feed(bad), [])

    def test_decode_known_reply_payloads(self):
        version = bytes([0xFF, PTO_REPLY_ID, 0x05, FUNC_VERSION, 3, 5])
        version += bytes([checksum(version[2:])])
        speed_payload = (
            (100).to_bytes(2, "little", signed=True)
            + (-20).to_bytes(2, "little", signed=True)
            + (30).to_bytes(2, "little", signed=True)
            + bytes([120])
        )
        speed = bytes([0xFF, PTO_REPLY_ID, 0x0A, FUNC_REPORT_SPEED]) + speed_payload
        speed += bytes([checksum(speed[2:])])
        encoder_payload = b"".join(
            value.to_bytes(4, "little", signed=True) for value in [1, -2, 3, -4]
        )
        encoder = (
            bytes([0xFF, PTO_REPLY_ID, 0x13, FUNC_REPORT_ENCODER])
            + encoder_payload
        )
        encoder += bytes([checksum(encoder[2:])])

        self.assertEqual(decode_reply(version)["name"], "version")
        self.assertEqual(decode_reply(version)["major"], 3)
        self.assertEqual(decode_reply(speed)["vx"], 100)
        self.assertEqual(decode_reply(speed)["voltage_z10"], 120)
        self.assertEqual(decode_reply(encoder)["counts"], [1, -2, 3, -4])

    def test_decode_runtime_parameter_replies(self):
        car_type = bytes([0xFF, PTO_REPLY_ID, 0x05, 0x15, 0x06, 0x00])
        car_type += bytes([checksum(car_type[2:])])
        pid_payload = (
            (1250).to_bytes(2, "little")
            + (60).to_bytes(2, "little")
            + (500).to_bytes(2, "little")
        )
        motor_pid = bytes([0xFF, PTO_REPLY_ID, 0x09, FUNC_SET_MOTOR_PID]) + pid_payload
        motor_pid += bytes([checksum(motor_pid[2:])])
        can_beep = bytes([0xFF, PTO_REPLY_ID, 0x04, 0x60, 0x01])
        can_beep += bytes([checksum(can_beep[2:])])
        ackerman = bytes([0xFF, PTO_REPLY_ID, 0x05, FUNC_AKM_DEF_ANGLE, 0x01, 0x64])
        ackerman += bytes([checksum(ackerman[2:])])

        self.assertEqual(decode_reply(car_type)["name"], "car_type")
        self.assertEqual(decode_reply(car_type)["car_type"], 0x06)
        self.assertEqual(decode_reply(motor_pid)["name"], "motor_pid")
        self.assertEqual(decode_reply(motor_pid)["kp"], 1.25)
        self.assertEqual(decode_reply(can_beep)["name"], "can_rx_beep")
        self.assertEqual(decode_reply(can_beep)["value"], 1)
        self.assertEqual(decode_reply(ackerman)["name"], "ackerman_default")
        self.assertEqual(decode_reply(ackerman)["angle"], 100)

    def test_decode_motor_pwm_reply(self):
        payload = b"".join(
            value.to_bytes(2, "little", signed=True)
            for value in [1620, -1620, 3600, -3600]
        )
        motor = bytes([0xFF, PTO_REPLY_ID, 0x0B, FUNC_MOTOR]) + payload
        motor += bytes([checksum(motor[2:])])

        reply = decode_reply(motor)

        self.assertEqual(reply["name"], "motor_pwm")
        self.assertEqual(reply["pwm"], [1620, -1620, 3600, -3600])

    def test_decode_rejects_malformed_reply(self):
        with self.assertRaises(ProtocolError):
            decode_reply(bytes([0xFF, PTO_REPLY_ID, 0x03, FUNC_AUTO_REPORT, 0]))

    def test_reply_match_filter_skips_unrelated_auto_report_frames(self):
        self.assertFalse(reply_matches({"function": FUNC_REPORT_ENCODER}, {FUNC_VERSION}))
        self.assertTrue(reply_matches({"function": FUNC_VERSION}, {FUNC_VERSION}))
        self.assertTrue(reply_matches({"function": FUNC_REPORT_SPEED}, None))

    def test_request_parser_keeps_handler_and_function_number_separate(self):
        args = build_parser().parse_args(["request", "--func", "0x0d"])

        self.assertTrue(callable(args.func))
        self.assertEqual(args.request_func, FUNC_REPORT_ENCODER)

    def test_params_parser_registers_command_handler(self):
        args = build_parser().parse_args(["params"])

        self.assertTrue(callable(args.func))
        self.assertEqual(args.command, "params")

    def test_motor_state_parser_requests_motor_function(self):
        args = build_parser().parse_args(["motor-state"])

        self.assertTrue(callable(args.func))
        self.assertEqual(args.command, "motor-state")

    def test_encoder_state_parser_requests_encoder_function(self):
        args = build_parser().parse_args(["encoder-state"])

        self.assertTrue(callable(args.func))
        self.assertEqual(args.command, "encoder-state")

    def test_speed_state_parser_requests_speed_function(self):
        args = build_parser().parse_args(["speed-state"])

        self.assertTrue(callable(args.func))
        self.assertEqual(args.command, "speed-state")

    def test_imu_state_parser_requests_icm_raw_function(self):
        args = build_parser().parse_args(["imu-state"])

        self.assertTrue(callable(args.func))
        self.assertEqual(args.command, "imu-state")

    def test_attitude_state_parser_requests_attitude_function(self):
        args = build_parser().parse_args(["attitude-state"])

        self.assertTrue(callable(args.func))
        self.assertEqual(args.command, "attitude-state")

    def test_clear_yaw_parser_registers_command_handler(self):
        args = build_parser().parse_args(["clear-yaw"])

        self.assertTrue(callable(args.func))
        self.assertEqual(args.command, "clear-yaw")

    def test_reset_flash_parser_registers_command_handler(self):
        args = build_parser().parse_args(["reset-flash"])

        self.assertTrue(callable(args.func))
        self.assertEqual(args.command, "reset-flash")

    def test_motion_trace_parser_registers_command_handler(self):
        args = build_parser().parse_args(
            [
                "motion-trace",
                "--vx",
                "100",
                "--vy",
                "0",
                "--vz",
                "0",
                "--duration",
                "1.5",
                "--interval",
                "0.2",
                "--output",
                "trace.csv",
            ]
        )

        self.assertTrue(callable(args.func))
        self.assertEqual(args.command, "motion-trace")
        self.assertEqual(args.vx, 100)
        self.assertEqual(args.duration, 1.5)
        self.assertEqual(args.interval, 0.2)
        self.assertEqual(args.output, "trace.csv")

    def test_rgb_parsers_register_command_handlers(self):
        rgb = build_parser().parse_args(
            ["rgb", "--index", "all", "--red", "10", "--green", "20", "--blue", "30"]
        )
        effect = build_parser().parse_args(
            ["rgb-effect", "--effect", "3", "--speed", "5", "--color", "1"]
        )

        self.assertTrue(callable(rgb.func))
        self.assertEqual(rgb.index, 0xFF)
        self.assertEqual(rgb.green, 20)
        self.assertTrue(callable(effect.func))
        self.assertEqual(effect.command, "rgb-effect")

    def test_oled_parser_registers_command_handler(self):
        args = build_parser().parse_args(["oled", "--flag", "2"])

        self.assertTrue(callable(args.func))
        self.assertEqual(args.command, "oled")
        self.assertEqual(args.flag, 2)

    def test_pwm_servo_parsers_register_command_handlers(self):
        one = build_parser().parse_args(["pwm-servo", "--index", "1", "--angle", "90"])
        all_channels = build_parser().parse_args(
            ["pwm-servo-all", "--j1", "0", "--j2", "45", "--j3", "90", "--j4", "180"]
        )

        self.assertTrue(callable(one.func))
        self.assertEqual(one.command, "pwm-servo")
        self.assertEqual(one.index, 1)
        self.assertTrue(callable(all_channels.func))
        self.assertEqual(all_channels.command, "pwm-servo-all")
        self.assertEqual(all_channels.j4, 180)

    def test_ackerman_parsers_register_command_handlers(self):
        default_angle = build_parser().parse_args(
            ["ackerman-default", "--angle", "100", "--save"]
        )
        steer = build_parser().parse_args(
            ["ackerman-steer", "--angle", "-30", "--with-car"]
        )

        self.assertTrue(callable(default_angle.func))
        self.assertEqual(default_angle.command, "ackerman-default")
        self.assertEqual(default_angle.angle, 100)
        self.assertTrue(default_angle.save)
        self.assertTrue(callable(steer.func))
        self.assertEqual(steer.command, "ackerman-steer")
        self.assertEqual(steer.angle, -30)
        self.assertTrue(steer.with_car)

    def test_car_run_parser_registers_command_handler(self):
        args = build_parser().parse_args(
            ["car-run", "run", "--speed", "50", "--yaw-adjust"]
        )

        self.assertEqual(args.func.__name__, "_command_car_run")
        self.assertEqual(args.state, "run")
        self.assertEqual(args.speed, 50)
        self.assertTrue(args.yaw_adjust)

    def test_pid_parser_registers_command_handler(self):
        args = build_parser().parse_args(
            [
                "pid",
                "motor",
                "--kp",
                "0.8",
                "--ki",
                "0.02",
                "--kd",
                "0.1",
                "--save",
            ]
        )

        self.assertTrue(callable(args.func))
        self.assertEqual(args.command, "pid")
        self.assertEqual(args.target, "motor")
        self.assertEqual(args.kp, 0.8)
        self.assertEqual(args.ki, 0.02)
        self.assertEqual(args.kd, 0.1)
        self.assertTrue(args.save)

    def test_format_trace_row_outputs_stable_csv_columns(self):
        row = format_trace_row(
            elapsed_s=0.25,
            target=(100, 0, -50),
            speed={"vx": 91, "vy": 2, "vz": -44},
            motor={"pwm": [2050, 2060, 2040, 2070]},
            encoder={"counts": [10, 11, 12, 13]},
        )

        self.assertEqual(
            row,
            "0.250,100,0,-50,91,2,-44,2050,2060,2040,2070,10,11,12,13",
        )


if __name__ == "__main__":
    unittest.main()
