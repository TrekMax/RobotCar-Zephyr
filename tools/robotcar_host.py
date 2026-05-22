#!/usr/bin/env python3
"""RobotCar USART1 host-side debug tool."""

from __future__ import annotations

PTO_HEAD = 0xFF
PTO_DEVICE_ID = 0xFC
PTO_REPLY_ID = 0xFB
SAVE_VERIFY = 0x5F

FUNC_AUTO_REPORT = 0x01
FUNC_BEEP = 0x02
FUNC_REPORT_SPEED = 0x0A
FUNC_REPORT_IMU_ATT = 0x0C
FUNC_REPORT_ENCODER = 0x0D
FUNC_REPORT_ICM_RAW = 0x0E
FUNC_RESET_STATE = 0x0F
FUNC_MOTOR = 0x10
FUNC_MOTION = 0x12
FUNC_REQUEST_DATA = 0x50
FUNC_VERSION = 0x51


class ProtocolError(ValueError):
    """Raised when a RobotCar protocol frame is malformed."""


class FrameParser:
    def feed(self, data: bytes) -> list[dict[str, object]]:
        return []


def checksum(data: bytes) -> int:
    return 0


def pack_frame(function: int, payload: bytes = b"") -> bytes:
    return b""


def build_motion(vx: int, vy: int, vz: int, yaw_adjust: bool = False) -> bytes:
    return b""


def decode_reply(frame: bytes) -> dict[str, object]:
    raise ProtocolError("not implemented")


def main() -> int:
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
