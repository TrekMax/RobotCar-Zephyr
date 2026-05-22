import unittest

from tools.robotcar_host import (
    FUNC_AUTO_REPORT,
    FUNC_MOTION,
    FUNC_REPORT_ENCODER,
    FUNC_REPORT_SPEED,
    FUNC_REQUEST_DATA,
    FUNC_VERSION,
    PTO_DEVICE_ID,
    PTO_HEAD,
    PTO_REPLY_ID,
    FrameParser,
    ProtocolError,
    build_motion,
    build_parser,
    checksum,
    decode_reply,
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


if __name__ == "__main__":
    unittest.main()
