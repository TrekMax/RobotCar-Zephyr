#!/usr/bin/env python3
"""RobotCar USART1 host-side debug tool."""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass

PTO_HEAD = 0xFF
PTO_DEVICE_ID = 0xFC
PTO_REPLY_ID = 0xFB
SAVE_VERIFY = 0x5F

MAX_PAYLOAD = 24

FUNC_AUTO_REPORT = 0x01
FUNC_BEEP = 0x02
FUNC_PWM_SERVO = 0x03
FUNC_PWM_SERVO_ALL = 0x04
FUNC_RGB = 0x05
FUNC_RGB_EFFECT = 0x06
FUNC_REPORT_SPEED = 0x0A
FUNC_REPORT_MPU_RAW = 0x0B
FUNC_REPORT_IMU_ATT = 0x0C
FUNC_REPORT_ENCODER = 0x0D
FUNC_REPORT_ICM_RAW = 0x0E
FUNC_RESET_STATE = 0x0F
FUNC_MOTOR = 0x10
FUNC_CAR_RUN = 0x11
FUNC_MOTION = 0x12
FUNC_SET_MOTOR_PID = 0x13
FUNC_SET_YAW_PID = 0x14
FUNC_CAR_TYPE = 0x15
FUNC_AKM_DEF_ANGLE = 0x30
FUNC_AKM_STEER_ANGLE = 0x31
FUNC_REQUEST_DATA = 0x50
FUNC_VERSION = 0x51
FUNC_CAN_RX_BEEP = 0x60
FUNC_OLED_FLAG = 0x70
FUNC_RESET_FLASH = 0xA0
FUNC_TEST_MODE = 0xA1
FUNC_TEST_CLEAR_YAW = 0xA2

PARAM_REQUESTS = (
    FUNC_CAR_TYPE,
    FUNC_SET_MOTOR_PID,
    FUNC_SET_YAW_PID,
    FUNC_AKM_DEF_ANGLE,
    FUNC_CAN_RX_BEEP,
    FUNC_OLED_FLAG,
    FUNC_TEST_MODE,
)

CAR_RUN_STATES = {
    "stop": 0,
    "run": 1,
    "back": 2,
    "left": 3,
    "right": 4,
    "spin-left": 5,
    "spin-right": 6,
    "brake": 7,
}


class ProtocolError(ValueError):
    """Raised when a RobotCar protocol frame is malformed."""


@dataclass(frozen=True)
class ParsedFrame:
    device_id: int
    function: int
    payload: bytes
    raw: bytes


class FrameParser:
    def __init__(self, expected_device_id: int = PTO_REPLY_ID) -> None:
        self.expected_device_id = expected_device_id
        self._state = "head"
        self._buffer = bytearray()
        self._frame_len = 0

    def feed(self, data: bytes) -> list[dict[str, object]]:
        frames: list[dict[str, object]] = []
        for byte in data:
            frame = self._feed_byte(byte)
            if frame is not None:
                frames.append(
                    {
                        "device_id": frame.device_id,
                        "function": frame.function,
                        "payload": frame.payload,
                        "raw": frame.raw,
                    }
                )
        return frames

    def _reset(self) -> None:
        self._state = "head"
        self._buffer.clear()
        self._frame_len = 0

    def _feed_byte(self, byte: int) -> ParsedFrame | None:
        if self._state == "head":
            if byte == PTO_HEAD:
                self._buffer = bytearray([byte])
                self._state = "device"
            return None

        if self._state == "device":
            if byte == PTO_HEAD:
                self._buffer = bytearray([byte])
                return None
            if byte != self.expected_device_id:
                self._reset()
                return None
            self._buffer.append(byte)
            self._state = "length"
            return None

        if self._state == "length":
            if byte < 3 or byte > MAX_PAYLOAD + 3:
                self._reset()
                return None
            self._frame_len = byte
            self._buffer.append(byte)
            self._state = "body"
            return None

        self._buffer.append(byte)
        if len(self._buffer) < self._frame_len + 2:
            return None

        raw = bytes(self._buffer)
        self._reset()
        try:
            _validate_frame(raw, expected_device_id=self.expected_device_id)
        except ProtocolError:
            return None
        return ParsedFrame(
            device_id=raw[1],
            function=raw[3],
            payload=raw[4:-1],
            raw=raw,
        )


def checksum(data: bytes) -> int:
    return sum(data) & 0xFF


def pack_frame(function: int, payload: bytes = b"") -> bytes:
    if not 0 <= function <= 0xFF:
        raise ProtocolError("function must fit in one byte")
    if len(payload) > MAX_PAYLOAD:
        raise ProtocolError(f"payload too large: {len(payload)}")
    frame_len = len(payload) + 3
    frame = bytearray([PTO_HEAD, PTO_DEVICE_ID, frame_len, function])
    frame.extend(payload)
    frame.append(checksum(bytes(frame[2:])))
    return bytes(frame)


def build_motion(vx: int, vy: int, vz: int, yaw_adjust: bool = False) -> bytes:
    payload = bytearray([0x80 if yaw_adjust else 0x00])
    for value in (vx, vy, vz):
        payload.extend(int(value).to_bytes(2, "little", signed=True))
    return pack_frame(FUNC_MOTION, bytes(payload))


def build_car_run(state: str, speed: int, yaw_adjust: bool = False) -> bytes:
    if state not in CAR_RUN_STATES:
        raise ProtocolError(f"car run state must be one of {sorted(CAR_RUN_STATES)}")
    if speed < 0 or speed > 0xFFFF:
        raise ProtocolError("car run speed must be in [0, 65535]")
    payload = bytearray([0x80 if yaw_adjust else 0x00, CAR_RUN_STATES[state]])
    payload.extend(speed.to_bytes(2, "little"))
    return pack_frame(FUNC_CAR_RUN, bytes(payload))


def build_pid(
    function: int,
    kp: float,
    ki: float,
    kd: float,
    save: bool = False,
) -> bytes:
    if function not in (FUNC_SET_MOTOR_PID, FUNC_SET_YAW_PID):
        raise ProtocolError("pid function must be motor or yaw pid")
    payload = bytearray()
    for gain in (kp, ki, kd):
        payload.extend(_encode_pid_gain(gain).to_bytes(2, "little"))
    payload.append(SAVE_VERIFY if save else 0)
    return pack_frame(function, bytes(payload))


def build_rgb(index: int, red: int, green: int, blue: int) -> bytes:
    if (index != 0xFF) and not (0 <= index < 14):
        raise ProtocolError("rgb index must be 0..13 or 0xff")
    payload = bytes(
        [
            index & 0xFF,
            _u8(red, "red"),
            _u8(green, "green"),
            _u8(blue, "blue"),
        ]
    )
    return pack_frame(FUNC_RGB, payload)


def build_rgb_effect(effect: int, speed: int, color: int = 0) -> bytes:
    if not 0 <= effect <= 6:
        raise ProtocolError("rgb effect must be in [0, 6]")
    if not 1 <= speed <= 10:
        raise ProtocolError("rgb speed must be in [1, 10]")
    if not 0 <= color <= 6:
        raise ProtocolError("rgb color must be in [0, 6]")
    return pack_frame(FUNC_RGB_EFFECT, bytes([effect, speed, color]))


def build_oled_flag(flag: int) -> bytes:
    if not 0 <= flag <= 4:
        raise ProtocolError("oled flag must be in [0, 4]")
    return pack_frame(FUNC_OLED_FLAG, bytes([flag]))


def build_pwm_servo(index: int, angle: int) -> bytes:
    if not 1 <= index <= 4:
        raise ProtocolError("pwm servo index must be in [1, 4]")
    return pack_frame(FUNC_PWM_SERVO, bytes([index, _servo_angle(angle)]))


def build_pwm_servo_all(angles: list[int] | tuple[int, ...]) -> bytes:
    if len(angles) != 4:
        raise ProtocolError("pwm servo all requires four angles")
    return pack_frame(FUNC_PWM_SERVO_ALL, bytes(_servo_angle(angle) for angle in angles))


def build_ackerman_default(angle: int, save: bool = False) -> bytes:
    return pack_frame(
        FUNC_AKM_DEF_ANGLE,
        bytes([1, _servo_angle(angle), SAVE_VERIFY if save else 0]),
    )


def build_ackerman_steer(angle: int, with_car: bool = False) -> bytes:
    if angle < -45 or angle > 45:
        raise ProtocolError("ackerman steering angle must be in [-45, 45]")
    return pack_frame(
        FUNC_AKM_STEER_ANGLE,
        bytes([0x81 if with_car else 1, angle & 0xFF]),
    )


def build_clear_yaw() -> bytes:
    return pack_frame(FUNC_TEST_CLEAR_YAW, bytes([1]))


def build_reset_flash() -> bytes:
    return pack_frame(FUNC_RESET_FLASH, bytes([SAVE_VERIFY]))


def decode_reply(frame: bytes) -> dict[str, object]:
    _validate_frame(frame, expected_device_id=PTO_REPLY_ID)
    function = frame[3]
    payload = frame[4:-1]
    result: dict[str, object] = {
        "device_id": frame[1],
        "function": function,
        "payload": payload,
        "raw": frame,
    }

    if function == FUNC_VERSION:
        if len(payload) < 2:
            raise ProtocolError("version payload too short")
        result.update({"name": "version", "major": payload[0], "minor": payload[1]})
    elif function == FUNC_REPORT_SPEED:
        if len(payload) < 7:
            raise ProtocolError("speed payload too short")
        result.update(
            {
                "name": "speed",
                "vx": _read_i16(payload, 0),
                "vy": _read_i16(payload, 2),
                "vz": _read_i16(payload, 4),
                "voltage_z10": payload[6],
            }
        )
    elif function == FUNC_REPORT_ENCODER:
        if len(payload) < 16:
            raise ProtocolError("encoder payload too short")
        result.update(
            {
                "name": "encoder",
                "counts": [_read_i32(payload, offset) for offset in range(0, 16, 4)],
            }
        )
    elif function in (FUNC_REPORT_MPU_RAW, FUNC_REPORT_ICM_RAW):
        if len(payload) < 18:
            raise ProtocolError("imu raw payload too short")
        values = [_read_i16(payload, offset) for offset in range(0, 18, 2)]
        result.update(
            {
                "name": "icm_raw" if function == FUNC_REPORT_ICM_RAW else "mpu_raw",
                "gyro": values[0:3],
                "accel": values[3:6],
                "compass": values[6:9],
            }
        )
    elif function == FUNC_REPORT_IMU_ATT:
        if len(payload) < 6:
            raise ProtocolError("attitude payload too short")
        roll = _read_i16(payload, 0)
        pitch = _read_i16(payload, 2)
        yaw = _read_i16(payload, 4)
        result.update(
            {
                "name": "attitude",
                "roll": roll / 10000.0,
                "pitch": pitch / 10000.0,
                "yaw": yaw / 10000.0,
                "raw": [roll, pitch, yaw],
            }
        )
    elif function == FUNC_CAR_TYPE:
        if len(payload) < 2:
            raise ProtocolError("car type payload too short")
        result.update({"name": "car_type", "car_type": payload[0]})
    elif function == FUNC_AKM_DEF_ANGLE:
        if len(payload) < 2:
            raise ProtocolError("ackerman default payload too short")
        result.update({"name": "ackerman_default", "id": payload[0], "angle": payload[1]})
    elif function in (FUNC_SET_MOTOR_PID, FUNC_SET_YAW_PID):
        if len(payload) < 6:
            raise ProtocolError("pid payload too short")
        result.update(
            {
                "name": "motor_pid"
                if function == FUNC_SET_MOTOR_PID
                else "yaw_pid",
                "kp": _read_u16(payload, 0) / 1000.0,
                "ki": _read_u16(payload, 2) / 1000.0,
                "kd": _read_u16(payload, 4) / 1000.0,
                "raw": [_read_u16(payload, offset) for offset in range(0, 6, 2)],
            }
        )
    elif function in (FUNC_CAN_RX_BEEP, FUNC_OLED_FLAG, FUNC_TEST_MODE):
        if len(payload) < 1:
            raise ProtocolError("state payload too short")
        names = {
            FUNC_CAN_RX_BEEP: "can_rx_beep",
            FUNC_OLED_FLAG: "oled_flag",
            FUNC_TEST_MODE: "test_mode",
        }
        result.update({"name": names[function], "value": payload[0]})
    elif function == FUNC_MOTOR:
        if len(payload) < 8:
            raise ProtocolError("motor pwm payload too short")
        result.update(
            {
                "name": "motor_pwm",
                "pwm": [_read_i16(payload, offset) for offset in range(0, 8, 2)],
            }
        )
    else:
        result.update({"name": f"func_0x{function:02X}"})

    return result


def _validate_frame(frame: bytes, expected_device_id: int) -> None:
    if len(frame) < 5:
        raise ProtocolError("frame too short")
    if frame[0] != PTO_HEAD:
        raise ProtocolError("bad frame head")
    if frame[1] != expected_device_id:
        raise ProtocolError("unexpected device id")
    frame_len = frame[2]
    if frame_len < 3 or frame_len > MAX_PAYLOAD + 3:
        raise ProtocolError("invalid frame length")
    if len(frame) != frame_len + 2:
        raise ProtocolError("frame length mismatch")
    if checksum(frame[2:-1]) != frame[-1]:
        raise ProtocolError("checksum mismatch")


def _read_i16(payload: bytes, offset: int) -> int:
    return int.from_bytes(payload[offset : offset + 2], "little", signed=True)


def _read_u16(payload: bytes, offset: int) -> int:
    return int.from_bytes(payload[offset : offset + 2], "little", signed=False)


def _read_i32(payload: bytes, offset: int) -> int:
    return int.from_bytes(payload[offset : offset + 4], "little", signed=True)


def _int8(value: int) -> int:
    if value < -100 or value > 100:
        raise ProtocolError("motor percent must be in [-100, 100]")
    return value & 0xFF


def _u8(value: int, name: str) -> int:
    if value < 0 or value > 255:
        raise ProtocolError(f"{name} must be in [0, 255]")
    return value


def _servo_angle(value: int) -> int:
    if value < 0 or value > 180:
        raise ProtocolError("pwm servo angle must be in [0, 180]")
    return value


def _encode_pid_gain(value: float) -> int:
    if not math.isfinite(value) or value < 0.0 or value > 10.0:
        raise ProtocolError("pid gain must be in [0, 10]")
    return int(value * 1000.0 + 0.5)


def _parse_int(text: str) -> int:
    return int(text, 0)


def _parse_rgb_index(text: str) -> int:
    if text.lower() == "all":
        return 0xFF
    value = _parse_int(text)
    if (value == 0xFF) or (0 <= value < 14):
        return value
    raise argparse.ArgumentTypeError("rgb index must be 0..13, 0xff, or all")


def _open_serial(port: str, baudrate: int, timeout: float):
    try:
        import serial  # type: ignore
    except ImportError as exc:
        raise SystemExit("missing dependency: install pyserial to use serial I/O") from exc
    try:
        ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            timeout=timeout,
            write_timeout=timeout,
            rtscts=False,
            dsrdtr=False,
            exclusive=True,
        )
    except serial.SerialException as exc:
        raise SystemExit(f"serial error: {exc}") from exc
    ser.dtr = False
    ser.rts = False
    return ser


def reply_matches(
    reply: dict[str, object], expected_functions: set[int] | None
) -> bool:
    return expected_functions is None or reply["function"] in expected_functions


def _send_and_optionally_wait(
    args: argparse.Namespace,
    frame: bytes,
    expected_functions: set[int] | None = None,
) -> int:
    with _open_serial(args.port, args.baudrate, args.timeout) as ser:
        ser.write(frame)
        ser.flush()
        if getattr(args, "wait", False):
            return _read_for(args, ser, expected_functions=expected_functions)
    print("sent", frame.hex(" "), flush=True)
    return 0


def _read_for(
    args: argparse.Namespace,
    ser,
    expected_functions: set[int] | None = None,
) -> int:
    reply = _read_matching_reply(args, ser, expected_functions)
    if reply is None:
        return 2
    print(_format_reply(reply), flush=True)
    if getattr(args, "monitor", False):
        seen = 1
        while True:
            reply = _read_matching_reply(args, ser, expected_functions)
            if reply is None:
                return 0 if seen else 2
            print(_format_reply(reply), flush=True)
            seen += 1
    return 0


def _read_matching_reply(
    args: argparse.Namespace,
    ser,
    expected_functions: set[int] | None = None,
) -> dict[str, object] | None:
    parser = FrameParser()
    deadline = time.monotonic() + args.timeout
    while time.monotonic() < deadline:
        data = ser.read(64)
        if not data:
            continue
        for frame in parser.feed(data):
            reply = decode_reply(frame["raw"])
            if not reply_matches(reply, expected_functions):
                continue
            return reply
    return None


def _format_reply(reply: dict[str, object]) -> str:
    name = reply["name"]
    if name == "version":
        return f"version V{reply['major']}.{reply['minor']}"
    if name == "speed":
        return (
            f"speed vx={reply['vx']} vy={reply['vy']} vz={reply['vz']} "
            f"voltage={reply['voltage_z10'] / 10.0:.1f}V"
        )
    if name == "encoder":
        return f"encoder counts={reply['counts']}"
    if name in ("icm_raw", "mpu_raw"):
        return (
            f"{name} gyro={reply['gyro']} accel={reply['accel']} "
            f"compass={reply['compass']}"
        )
    if name == "attitude":
        return f"attitude roll={reply['roll']:.4f} pitch={reply['pitch']:.4f} yaw={reply['yaw']:.4f}"
    if name == "car_type":
        return f"car_type value={reply['car_type']}"
    if name == "ackerman_default":
        return f"ackerman_default id={reply['id']} angle={reply['angle']}"
    if name in ("motor_pid", "yaw_pid"):
        return (
            f"{name} kp={reply['kp']:.3f} ki={reply['ki']:.3f} "
            f"kd={reply['kd']:.3f}"
        )
    if name in ("can_rx_beep", "oled_flag", "test_mode"):
        return f"{name} value={reply['value']}"
    if name == "motor_pwm":
        return f"motor_pwm values={reply['pwm']}"
    payload = reply["payload"]
    assert isinstance(payload, bytes)
    return f"{name} payload={payload.hex(' ')}"


def _request_frame(function: int, param: int = 0) -> bytes:
    return pack_frame(FUNC_REQUEST_DATA, bytes([function & 0xFF, param & 0xFF]))


def _request_reply(
    args: argparse.Namespace,
    ser,
    request_function: int,
    expected_functions: set[int],
) -> dict[str, object] | None:
    ser.write(_request_frame(request_function, 0))
    ser.flush()
    return _read_matching_reply(args, ser, expected_functions)


def format_trace_row(
    elapsed_s: float,
    target: tuple[int, int, int],
    speed: dict[str, object] | None,
    motor: dict[str, object] | None,
    encoder: dict[str, object] | None,
) -> str:
    speed_values = [
        int(speed.get("vx", 0)) if speed else 0,
        int(speed.get("vy", 0)) if speed else 0,
        int(speed.get("vz", 0)) if speed else 0,
    ]
    motor_values = list(motor.get("pwm", [0, 0, 0, 0])) if motor else [0, 0, 0, 0]
    encoder_values = (
        list(encoder.get("counts", [0, 0, 0, 0])) if encoder else [0, 0, 0, 0]
    )
    values: list[object] = [
        f"{elapsed_s:.3f}",
        target[0],
        target[1],
        target[2],
        *speed_values,
        *motor_values,
        *encoder_values,
    ]
    return ",".join(str(value) for value in values)


def _command_monitor(args: argparse.Namespace) -> int:
    args.monitor = True
    with _open_serial(args.port, args.baudrate, args.timeout) as ser:
        while True:
            _read_for(args, ser)


def _command_version(args: argparse.Namespace) -> int:
    args.wait = True
    return _send_and_optionally_wait(
        args, _request_frame(FUNC_VERSION, 0), expected_functions={FUNC_VERSION}
    )


def _command_status(args: argparse.Namespace) -> int:
    with _open_serial(args.port, args.baudrate, args.timeout) as ser:
        for function in (FUNC_VERSION, FUNC_AUTO_REPORT, FUNC_REPORT_ENCODER):
            ser.write(_request_frame(function, 0))
            ser.flush()
            time.sleep(0.05)
        args.monitor = True
        return _read_for(args, ser)


def _command_params(args: argparse.Namespace) -> int:
    status = 0
    with _open_serial(args.port, args.baudrate, args.timeout) as ser:
        for function in PARAM_REQUESTS:
            ser.write(_request_frame(function, 0))
            ser.flush()
            result = _read_for(args, ser, expected_functions={function})
            if result != 0:
                status = result
            time.sleep(0.02)
    return status


def _command_auto_report(args: argparse.Namespace) -> int:
    enabled = 1 if args.state == "on" else 0
    verify = SAVE_VERIFY if args.save else 0
    return _send_and_optionally_wait(args, pack_frame(FUNC_AUTO_REPORT, bytes([enabled, verify])))


def _command_motion(args: argparse.Namespace) -> int:
    return _send_and_optionally_wait(
        args, build_motion(args.vx, args.vy, args.vz, yaw_adjust=args.yaw_adjust)
    )


def _command_car_run(args: argparse.Namespace) -> int:
    return _send_and_optionally_wait(
        args, build_car_run(args.state, args.speed, yaw_adjust=args.yaw_adjust)
    )


def _command_pid(args: argparse.Namespace) -> int:
    function = FUNC_SET_MOTOR_PID if args.target == "motor" else FUNC_SET_YAW_PID
    return _send_and_optionally_wait(
        args, build_pid(function, args.kp, args.ki, args.kd, save=args.save)
    )


def _command_motor(args: argparse.Namespace) -> int:
    payload = bytes([_int8(args.m1), _int8(args.m2), _int8(args.m3), _int8(args.m4)])
    return _send_and_optionally_wait(args, pack_frame(FUNC_MOTOR, payload))


def _command_stop(args: argparse.Namespace) -> int:
    return _send_and_optionally_wait(args, pack_frame(FUNC_RESET_STATE, bytes([SAVE_VERIFY])))


def _command_beep(args: argparse.Namespace) -> int:
    if args.ms < 0 or args.ms > 0xFFFF:
        raise SystemExit("--ms must be in [0, 65535]")
    return _send_and_optionally_wait(args, pack_frame(FUNC_BEEP, args.ms.to_bytes(2, "little")))


def _command_rgb(args: argparse.Namespace) -> int:
    return _send_and_optionally_wait(
        args, build_rgb(args.index, args.red, args.green, args.blue)
    )


def _command_rgb_effect(args: argparse.Namespace) -> int:
    return _send_and_optionally_wait(
        args, build_rgb_effect(args.effect, args.speed, args.color)
    )


def _command_oled(args: argparse.Namespace) -> int:
    return _send_and_optionally_wait(args, build_oled_flag(args.flag))


def _command_pwm_servo(args: argparse.Namespace) -> int:
    return _send_and_optionally_wait(args, build_pwm_servo(args.index, args.angle))


def _command_pwm_servo_all(args: argparse.Namespace) -> int:
    return _send_and_optionally_wait(
        args, build_pwm_servo_all([args.j1, args.j2, args.j3, args.j4])
    )


def _command_ackerman_default(args: argparse.Namespace) -> int:
    return _send_and_optionally_wait(
        args, build_ackerman_default(args.angle, save=args.save)
    )


def _command_ackerman_steer(args: argparse.Namespace) -> int:
    return _send_and_optionally_wait(
        args, build_ackerman_steer(args.angle, with_car=args.with_car)
    )


def _command_request(args: argparse.Namespace) -> int:
    args.wait = True
    return _send_and_optionally_wait(
        args,
        _request_frame(args.request_func, args.param),
        expected_functions={args.request_func},
    )


def _command_motor_state(args: argparse.Namespace) -> int:
    args.wait = True
    return _send_and_optionally_wait(
        args, _request_frame(FUNC_MOTOR, 0), expected_functions={FUNC_MOTOR}
    )


def _command_encoder_state(args: argparse.Namespace) -> int:
    args.wait = True
    return _send_and_optionally_wait(
        args,
        _request_frame(FUNC_REPORT_ENCODER, 0),
        expected_functions={FUNC_REPORT_ENCODER},
    )


def _command_speed_state(args: argparse.Namespace) -> int:
    args.wait = True
    return _send_and_optionally_wait(
        args,
        _request_frame(FUNC_AUTO_REPORT, 0),
        expected_functions={FUNC_REPORT_SPEED},
    )


def _command_imu_state(args: argparse.Namespace) -> int:
    args.wait = True
    return _send_and_optionally_wait(
        args,
        _request_frame(FUNC_REPORT_ICM_RAW, 0),
        expected_functions={FUNC_REPORT_ICM_RAW},
    )


def _command_attitude_state(args: argparse.Namespace) -> int:
    args.wait = True
    return _send_and_optionally_wait(
        args,
        _request_frame(FUNC_REPORT_IMU_ATT, 0),
        expected_functions={FUNC_REPORT_IMU_ATT},
    )


def _command_clear_yaw(args: argparse.Namespace) -> int:
    return _send_and_optionally_wait(args, build_clear_yaw())


def _command_reset_flash(args: argparse.Namespace) -> int:
    return _send_and_optionally_wait(args, build_reset_flash())


def _command_motion_trace(args: argparse.Namespace) -> int:
    if args.duration <= 0.0:
        raise SystemExit("--duration must be > 0")
    if args.interval <= 0.0:
        raise SystemExit("--interval must be > 0")

    target = (args.vx, args.vy, args.vz)
    start = time.monotonic()
    deadline = start + args.duration
    next_sample = start
    status = 0
    output = open(args.output, "w", encoding="utf-8", newline="") if args.output else None

    header = (
        "t_s,target_vx,target_vy,target_vz,vx,vy,vz,"
        "m1,m2,m3,m4,e1,e2,e3,e4"
    )
    try:
        print(header, flush=True)
        if output:
            output.write(header + "\n")
        with _open_serial(args.port, args.baudrate, args.timeout) as ser:
            try:
                while time.monotonic() < deadline:
                    ser.write(build_motion(args.vx, args.vy, args.vz, args.yaw_adjust))
                    ser.flush()
                    speed = _request_reply(
                        args, ser, FUNC_AUTO_REPORT, {FUNC_REPORT_SPEED}
                    )
                    motor = _request_reply(args, ser, FUNC_MOTOR, {FUNC_MOTOR})
                    encoder = _request_reply(
                        args, ser, FUNC_REPORT_ENCODER, {FUNC_REPORT_ENCODER}
                    )
                    if (speed is None) or (motor is None) or (encoder is None):
                        status = 2
                    row = format_trace_row(
                        time.monotonic() - start, target, speed, motor, encoder
                    )
                    print(row, flush=True)
                    if output:
                        output.write(row + "\n")
                        output.flush()
                    next_sample += args.interval
                    delay = next_sample - time.monotonic()
                    if delay > 0.0:
                        time.sleep(delay)
            finally:
                ser.write(pack_frame(FUNC_RESET_STATE, bytes([SAVE_VERIFY])))
                ser.flush()
    finally:
        if output:
            output.close()
    return status


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--timeout", type=float, default=1.0)
    sub = parser.add_subparsers(dest="command", required=True)

    monitor = sub.add_parser("monitor")
    monitor.set_defaults(func=_command_monitor)

    version = sub.add_parser("version")
    version.set_defaults(func=_command_version)

    status = sub.add_parser("status")
    status.set_defaults(func=_command_status)

    params = sub.add_parser("params")
    params.set_defaults(func=_command_params)

    auto = sub.add_parser("auto-report")
    auto.add_argument("state", choices=("on", "off"))
    auto.add_argument("--save", action="store_true")
    auto.set_defaults(func=_command_auto_report)

    motion = sub.add_parser("motion")
    motion.add_argument("--vx", type=int, required=True)
    motion.add_argument("--vy", type=int, required=True)
    motion.add_argument("--vz", type=int, required=True)
    motion.add_argument("--yaw-adjust", action="store_true")
    motion.set_defaults(func=_command_motion)

    car_run = sub.add_parser("car-run")
    car_run.add_argument("state", choices=tuple(CAR_RUN_STATES))
    car_run.add_argument("--speed", type=int, required=True)
    car_run.add_argument("--yaw-adjust", action="store_true")
    car_run.set_defaults(func=_command_car_run)

    pid = sub.add_parser("pid")
    pid.add_argument("target", choices=("motor", "yaw"))
    pid.add_argument("--kp", type=float, required=True)
    pid.add_argument("--ki", type=float, required=True)
    pid.add_argument("--kd", type=float, required=True)
    pid.add_argument("--save", action="store_true")
    pid.set_defaults(func=_command_pid)

    motor = sub.add_parser("motor")
    for name in ("m1", "m2", "m3", "m4"):
        motor.add_argument(f"--{name}", type=int, required=True)
    motor.set_defaults(func=_command_motor)

    motor_state = sub.add_parser("motor-state")
    motor_state.set_defaults(func=_command_motor_state)

    encoder_state = sub.add_parser("encoder-state")
    encoder_state.set_defaults(func=_command_encoder_state)

    speed_state = sub.add_parser("speed-state")
    speed_state.set_defaults(func=_command_speed_state)

    imu_state = sub.add_parser("imu-state")
    imu_state.set_defaults(func=_command_imu_state)

    attitude_state = sub.add_parser("attitude-state")
    attitude_state.set_defaults(func=_command_attitude_state)

    clear_yaw = sub.add_parser("clear-yaw")
    clear_yaw.set_defaults(func=_command_clear_yaw)

    reset_flash = sub.add_parser("reset-flash")
    reset_flash.set_defaults(func=_command_reset_flash)

    trace = sub.add_parser("motion-trace")
    trace.add_argument("--vx", type=int, required=True)
    trace.add_argument("--vy", type=int, required=True)
    trace.add_argument("--vz", type=int, required=True)
    trace.add_argument("--duration", type=float, default=2.0)
    trace.add_argument("--interval", type=float, default=0.1)
    trace.add_argument("--yaw-adjust", action="store_true")
    trace.add_argument("--output")
    trace.set_defaults(func=_command_motion_trace)

    stop = sub.add_parser("stop")
    stop.set_defaults(func=_command_stop)

    beep = sub.add_parser("beep")
    beep.add_argument("--ms", type=int, required=True)
    beep.set_defaults(func=_command_beep)

    rgb = sub.add_parser("rgb")
    rgb.add_argument("--index", type=_parse_rgb_index, required=True)
    rgb.add_argument("--red", type=int, required=True)
    rgb.add_argument("--green", type=int, required=True)
    rgb.add_argument("--blue", type=int, required=True)
    rgb.set_defaults(func=_command_rgb)

    rgb_effect = sub.add_parser("rgb-effect")
    rgb_effect.add_argument("--effect", type=int, required=True)
    rgb_effect.add_argument("--speed", type=int, required=True)
    rgb_effect.add_argument("--color", type=int, default=0)
    rgb_effect.set_defaults(func=_command_rgb_effect)

    oled = sub.add_parser("oled")
    oled.add_argument("--flag", type=int, required=True)
    oled.set_defaults(func=_command_oled)

    pwm_servo = sub.add_parser("pwm-servo")
    pwm_servo.add_argument("--index", type=int, required=True)
    pwm_servo.add_argument("--angle", type=int, required=True)
    pwm_servo.set_defaults(func=_command_pwm_servo)

    pwm_servo_all = sub.add_parser("pwm-servo-all")
    for name in ("j1", "j2", "j3", "j4"):
        pwm_servo_all.add_argument(f"--{name}", type=int, required=True)
    pwm_servo_all.set_defaults(func=_command_pwm_servo_all)

    ackerman_default = sub.add_parser("ackerman-default")
    ackerman_default.add_argument("--angle", type=int, required=True)
    ackerman_default.add_argument("--save", action="store_true")
    ackerman_default.set_defaults(func=_command_ackerman_default)

    ackerman_steer = sub.add_parser("ackerman-steer")
    ackerman_steer.add_argument("--angle", type=int, required=True)
    ackerman_steer.add_argument("--with-car", action="store_true")
    ackerman_steer.set_defaults(func=_command_ackerman_steer)

    request = sub.add_parser("request")
    request.add_argument("--func", dest="request_func", type=_parse_int, required=True)
    request.add_argument("--param", type=_parse_int, default=0)
    request.set_defaults(func=_command_request)

    return parser


def main() -> int:
    args = build_parser().parse_args()
    try:
        return args.func(args)
    except ProtocolError as exc:
        print(f"protocol error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
