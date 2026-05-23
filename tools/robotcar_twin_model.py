"""Platform-independent digital twin model for RobotCar host tools."""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass(frozen=True)
class TwinPose:
    x_m: float = 0.0
    y_m: float = 0.0
    yaw_rad: float = 0.0


@dataclass
class TwinTelemetry:
    vx: int = 0
    vy: int = 0
    vz: int = 0
    voltage_v: float = 0.0
    motor_pwm: list[int] = field(default_factory=lambda: [0, 0, 0, 0])
    encoder_counts: list[int] = field(default_factory=lambda: [0, 0, 0, 0])
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0


@dataclass(frozen=True)
class TwinCommand:
    mode: str = "idle"
    vx: int = 0
    vy: int = 0
    vz: int = 0
    state: str = ""
    speed: int = 0
    yaw_adjust: bool = False

    @property
    def value(self) -> str:
        if self.mode == "motion":
            return f"{self.vx}/{self.vy}/{self.vz}"
        if self.mode == "car-run":
            return f"{self.state}/{self.speed}"
        return "-"


@dataclass
class RobotCarTwin:
    speed_scale: float = 0.001
    yaw_rate_scale: float = 0.001
    max_trail: int = 1000
    recording: bool = True
    pose: TwinPose = field(default_factory=TwinPose)
    telemetry: TwinTelemetry = field(default_factory=TwinTelemetry)
    command: TwinCommand = field(default_factory=TwinCommand)
    trail: list[TwinPose] = field(default_factory=lambda: [TwinPose()])
    _has_attitude_yaw: bool = False

    def apply_reply(self, reply: dict[str, object], dt_s: float = 0.0) -> None:
        name = reply.get("name")
        if name == "speed":
            self._apply_speed(reply, dt_s)
        elif name == "motor_pwm":
            self.telemetry.motor_pwm = _int_list(reply.get("pwm"), 4)
        elif name == "encoder":
            self.telemetry.encoder_counts = _int_list(reply.get("counts"), 4)
        elif name == "attitude":
            self._apply_attitude(reply)

    def set_motion_command(
        self,
        vx: int,
        vy: int,
        vz: int,
        yaw_adjust: bool = False,
    ) -> None:
        self.command = TwinCommand(
            mode="motion",
            vx=vx,
            vy=vy,
            vz=vz,
            yaw_adjust=yaw_adjust,
        )

    def set_car_run_command(
        self,
        state: str,
        speed: int,
        yaw_adjust: bool = False,
    ) -> None:
        self.command = TwinCommand(
            mode="car-run",
            state=state,
            speed=speed,
            yaw_adjust=yaw_adjust,
        )

    def set_idle_command(self) -> None:
        self.command = TwinCommand()

    def reset_pose(self) -> None:
        self.pose = TwinPose()
        self.trail = [self.pose]
        self._has_attitude_yaw = False

    def clear_trail(self) -> None:
        self.trail = [self.pose]

    def _apply_speed(self, reply: dict[str, object], dt_s: float) -> None:
        self.telemetry.vx = int(reply.get("vx", 0))
        self.telemetry.vy = int(reply.get("vy", 0))
        self.telemetry.vz = int(reply.get("vz", 0))
        self.telemetry.voltage_v = float(reply.get("voltage_z10", 0)) / 10.0
        if dt_s <= 0.0:
            return

        yaw = self.pose.yaw_rad
        if not self._has_attitude_yaw:
            yaw = _normalize_angle(yaw + self.telemetry.vz * self.yaw_rate_scale * dt_s)

        dx_body = self.telemetry.vx * self.speed_scale * dt_s
        dy_body = self.telemetry.vy * self.speed_scale * dt_s
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        self.pose = TwinPose(
            x_m=self.pose.x_m + cos_yaw * dx_body - sin_yaw * dy_body,
            y_m=self.pose.y_m + sin_yaw * dx_body + cos_yaw * dy_body,
            yaw_rad=yaw,
        )
        if self.recording:
            self._append_trail()

    def _apply_attitude(self, reply: dict[str, object]) -> None:
        self.telemetry.roll_rad = float(reply.get("roll", self.telemetry.roll_rad))
        self.telemetry.pitch_rad = float(reply.get("pitch", self.telemetry.pitch_rad))
        self.telemetry.yaw_rad = float(reply.get("yaw", self.telemetry.yaw_rad))
        self.pose = TwinPose(
            x_m=self.pose.x_m,
            y_m=self.pose.y_m,
            yaw_rad=_normalize_angle(self.telemetry.yaw_rad),
        )
        self._has_attitude_yaw = True

    def _append_trail(self) -> None:
        self.trail.append(self.pose)
        if len(self.trail) > self.max_trail:
            self.trail = self.trail[-self.max_trail :]


def format_twin_csv_header() -> str:
    return (
        "t_s,x_m,y_m,yaw_rad,vx,vy,vz,voltage_v,"
        "m1,m2,m3,m4,command_mode,command_value,yaw_adjust"
    )


def format_twin_csv_row(elapsed_s: float, twin: RobotCarTwin) -> str:
    motor = (twin.telemetry.motor_pwm + [0, 0, 0, 0])[:4]
    values: list[object] = [
        f"{elapsed_s:.3f}",
        f"{twin.pose.x_m:.4f}",
        f"{twin.pose.y_m:.4f}",
        f"{twin.pose.yaw_rad:.4f}",
        twin.telemetry.vx,
        twin.telemetry.vy,
        twin.telemetry.vz,
        f"{twin.telemetry.voltage_v:.1f}",
        *motor,
        twin.command.mode,
        twin.command.value,
        1 if twin.command.yaw_adjust else 0,
    ]
    return ",".join(str(value) for value in values)


def _int_list(values: object, expected_len: int) -> list[int]:
    if not isinstance(values, (list, tuple)):
        return [0] * expected_len
    result = [int(value) for value in values[:expected_len]]
    return (result + [0] * expected_len)[:expected_len]


def _normalize_angle(value: float) -> float:
    return math.atan2(math.sin(value), math.cos(value))
