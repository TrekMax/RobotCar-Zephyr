"""Model helpers for the RobotCar PyQt6 host GUI."""

from __future__ import annotations

from dataclasses import dataclass, field

from tools.robotcar_host import (
    FUNC_AUTO_REPORT,
    FUNC_BEEP,
    FUNC_CAR_TYPE,
    FUNC_MOTOR,
    FUNC_REPORT_ENCODER,
    FUNC_REPORT_IMU_ATT,
    FUNC_REPORT_SPEED,
    FUNC_REQUEST_DATA,
    FUNC_RESET_STATE,
    FUNC_SET_MOTOR_PID,
    FUNC_SET_YAW_PID,
    FUNC_VERSION,
    SAVE_VERIFY,
    ProtocolError,
    build_car_run,
    build_motion,
    build_oled_flag,
    build_pid,
    build_clear_yaw,
    pack_frame,
)

GUI_MOTION_LIMIT = 1200
GUI_CAR_RUN_SPEED_LIMIT = 500


class GuiInputError(ValueError):
    """Raised when GUI input is outside the safe debug range."""


@dataclass(frozen=True)
class PollRequest:
    label: str
    request_function: int
    expected_function: int


@dataclass
class GuiStatus:
    version: str = "-"
    speed: str = "-"
    motor: str = "-"
    encoder: str = "-"
    attitude: str = "-"
    car_type: str = "-"
    motor_pid: str = "-"
    yaw_pid: str = "-"
    last: str = "-"
    values: dict[str, str] = field(default_factory=dict)

    def update(self, reply: dict[str, object]) -> None:
        text = format_status_value(reply)
        name = str(reply.get("name", "unknown"))
        self.values[name] = text
        self.last = f"{name}: {text}"
        if name == "version":
            self.version = text
        elif name == "speed":
            self.speed = text
        elif name == "motor_pwm":
            self.motor = text
        elif name == "encoder":
            self.encoder = text
        elif name == "attitude":
            self.attitude = text
        elif name == "car_type":
            self.car_type = text
        elif name == "motor_pid":
            self.motor_pid = text
        elif name == "yaw_pid":
            self.yaw_pid = text


def poll_plan() -> tuple[PollRequest, ...]:
    return (
        PollRequest("version", FUNC_VERSION, FUNC_VERSION),
        PollRequest("speed", FUNC_AUTO_REPORT, FUNC_REPORT_SPEED),
        PollRequest("motor", FUNC_MOTOR, FUNC_MOTOR),
        PollRequest("encoder", FUNC_REPORT_ENCODER, FUNC_REPORT_ENCODER),
        PollRequest("attitude", FUNC_REPORT_IMU_ATT, FUNC_REPORT_IMU_ATT),
        PollRequest("car_type", FUNC_CAR_TYPE, FUNC_CAR_TYPE),
        PollRequest("motor_pid", FUNC_SET_MOTOR_PID, FUNC_SET_MOTOR_PID),
        PollRequest("yaw_pid", FUNC_SET_YAW_PID, FUNC_SET_YAW_PID),
    )


def build_poll_request(item: PollRequest) -> bytes:
    return pack_frame(
        FUNC_REQUEST_DATA,
        bytes([item.request_function & 0xFF, 0]),
    )


def build_gui_motion(
    vx: int,
    vy: int,
    vz: int,
    yaw_adjust: bool = False,
) -> bytes:
    for name, value in (("vx", vx), ("vy", vy), ("vz", vz)):
        _check_int_range(name, value, -GUI_MOTION_LIMIT, GUI_MOTION_LIMIT)
    try:
        return build_motion(vx, vy, vz, yaw_adjust=yaw_adjust)
    except ProtocolError as exc:
        raise GuiInputError(str(exc)) from exc


def build_gui_car_run(state: str, speed: int, yaw_adjust: bool = False) -> bytes:
    _check_int_range("speed", speed, 0, GUI_CAR_RUN_SPEED_LIMIT)
    try:
        return build_car_run(state, speed, yaw_adjust=yaw_adjust)
    except ProtocolError as exc:
        raise GuiInputError(str(exc)) from exc


def build_gui_stop() -> bytes:
    return pack_frame(FUNC_RESET_STATE, bytes([SAVE_VERIFY]))


def build_gui_clear_yaw() -> bytes:
    return build_clear_yaw()


def build_gui_oled(flag: int) -> bytes:
    try:
        return build_oled_flag(flag)
    except ProtocolError as exc:
        raise GuiInputError(str(exc)) from exc


def build_gui_beep(ms: int) -> bytes:
    _check_int_range("beep ms", ms, 0, 0xFFFF)
    return pack_frame(FUNC_BEEP, ms.to_bytes(2, "little"))


def build_gui_pid(
    target: str,
    kp: float,
    ki: float,
    kd: float,
    save: bool = False,
) -> bytes:
    if target == "motor":
        function = FUNC_SET_MOTOR_PID
    elif target == "yaw":
        function = FUNC_SET_YAW_PID
    else:
        raise GuiInputError("pid target must be motor or yaw")
    try:
        return build_pid(function, kp, ki, kd, save=save)
    except ProtocolError as exc:
        raise GuiInputError(str(exc)) from exc


def format_status_value(reply: dict[str, object]) -> str:
    name = reply.get("name")
    if name == "version":
        return f"V{reply.get('major', 0)}.{reply.get('minor', 0)}"
    if name == "speed":
        voltage = float(reply.get("voltage_z10", 0)) / 10.0
        return (
            f"Vx {reply.get('vx', 0)}  Vy {reply.get('vy', 0)}  "
            f"Vz {reply.get('vz', 0)}  {voltage:.1f} V"
        )
    if name == "motor_pwm":
        return _join_values(reply.get("pwm", []))
    if name == "encoder":
        return _join_values(reply.get("counts", []))
    if name == "attitude":
        return (
            f"roll {float(reply.get('roll', 0.0)):.4f}  "
            f"pitch {float(reply.get('pitch', 0.0)):.4f}  "
            f"yaw {float(reply.get('yaw', 0.0)):.4f}"
        )
    if name in ("motor_pid", "yaw_pid"):
        return (
            f"Kp {float(reply.get('kp', 0.0)):.3f}  "
            f"Ki {float(reply.get('ki', 0.0)):.3f}  "
            f"Kd {float(reply.get('kd', 0.0)):.3f}"
        )
    if name in ("car_type", "can_rx_beep", "oled_flag", "test_mode"):
        return str(reply.get("value", reply.get("car_type", "-")))
    payload = reply.get("payload")
    if isinstance(payload, bytes):
        return payload.hex(" ")
    return str(reply)


def _check_int_range(name: str, value: int, low: int, high: int) -> None:
    if value < low or value > high:
        raise GuiInputError(f"{name} must be in [{low}, {high}]")


def _join_values(values: object) -> str:
    if not isinstance(values, (list, tuple)):
        return "-"
    return ", ".join(str(value) for value in values)
