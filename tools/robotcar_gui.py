#!/usr/bin/env python3
"""PyQt6 host GUI for RobotCar Zephyr firmware."""

from __future__ import annotations

import queue
import sys
import time
import math
from pathlib import Path

if __package__ is None or __package__ == "":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

try:
    from PyQt6 import QtCore, QtGui, QtWidgets
except ImportError as exc:  # pragma: no cover - depends on workstation setup.
    raise SystemExit("missing dependency: install PyQt6 to use the GUI") from exc

from tools.robotcar_gui_model import (
    GUI_CAR_RUN_SPEED_LIMIT,
    GUI_MOTION_LIMIT,
    GuiInputError,
    GuiStatus,
    build_gui_beep,
    build_gui_car_run,
    build_gui_clear_yaw,
    build_gui_motion,
    build_gui_oled,
    build_gui_pid,
    build_gui_stop,
    build_poll_request,
    poll_plan,
)
from tools.robotcar_host import FrameParser, ProtocolError, decode_reply, _open_serial
from tools.robotcar_twin_model import RobotCarTwin


class SerialThread(QtCore.QThread):
    reply_received = QtCore.pyqtSignal(object)
    message = QtCore.pyqtSignal(str)
    connection_changed = QtCore.pyqtSignal(bool)

    def __init__(
        self,
        port: str,
        baudrate: int,
        reply_timeout: float = 0.25,
        poll_interval: float = 0.2,
    ) -> None:
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self.reply_timeout = reply_timeout
        self.poll_interval = poll_interval
        self._commands: queue.Queue[bytes] = queue.Queue()
        self._stop_requested = False

    def send_frame(self, frame: bytes) -> None:
        self._commands.put(frame)

    def stop_thread(self) -> None:
        self._stop_requested = True

    def run(self) -> None:
        parser = FrameParser()
        plan = poll_plan()
        poll_index = 0
        ser = None
        try:
            ser = _open_serial(self.port, self.baudrate, timeout=0.05)
            self.connection_changed.emit(True)
            self.message.emit(f"connected {self.port} @ {self.baudrate}")
            self._write_frame(ser, build_gui_stop())
            next_poll = 0.0
            while not self._stop_requested:
                self._drain_commands(ser)
                now = time.monotonic()
                if now >= next_poll:
                    item = plan[poll_index % len(plan)]
                    poll_index += 1
                    self._write_frame(ser, build_poll_request(item))
                    self._read_replies(ser, parser, item.expected_function)
                    next_poll = time.monotonic() + self.poll_interval
                else:
                    self._read_replies(ser, parser, None, max_wait=0.05)
        except BaseException as exc:  # pragma: no cover - serial hardware dependent.
            self.message.emit(f"serial error: {exc}")
        finally:
            if ser is not None:
                try:
                    self._write_frame(ser, build_gui_stop())
                except BaseException:
                    pass
                try:
                    ser.close()
                except BaseException:
                    pass
            self.connection_changed.emit(False)
            self.message.emit("disconnected")

    def _drain_commands(self, ser) -> None:
        while True:
            try:
                frame = self._commands.get_nowait()
            except queue.Empty:
                return
            self._write_frame(ser, frame)

    def _write_frame(self, ser, frame: bytes) -> None:
        ser.write(frame)
        ser.flush()

    def _read_replies(
        self,
        ser,
        parser: FrameParser,
        expected_function: int | None,
        max_wait: float | None = None,
    ) -> None:
        deadline = time.monotonic() + (max_wait if max_wait is not None else self.reply_timeout)
        while (not self._stop_requested) and time.monotonic() < deadline:
            data = ser.read(64)
            if not data:
                continue
            for frame in parser.feed(data):
                try:
                    reply = decode_reply(frame["raw"])
                except ProtocolError as exc:
                    self.message.emit(f"drop frame: {exc}")
                    continue
                self.reply_received.emit(reply)
                if expected_function is not None and reply["function"] == expected_function:
                    return


class TwinCanvas(QtWidgets.QWidget):
    def __init__(self, twin: RobotCarTwin) -> None:
        super().__init__()
        self.twin = twin
        self.pixels_per_meter = 180.0
        self.setMinimumSize(460, 260)

    def paintEvent(self, event) -> None:  # noqa: N802 - Qt override.
        del event
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), QtGui.QColor("#f7f8fa"))
        self._draw_grid(painter)
        self._draw_trail(painter)
        self._draw_robot(painter)
        self._draw_overlay(painter)
        painter.end()

    def _center(self) -> QtCore.QPointF:
        return QtCore.QPointF(self.width() / 2.0, self.height() / 2.0)

    def _to_screen(self, x_m: float, y_m: float) -> QtCore.QPointF:
        center = self._center()
        return QtCore.QPointF(
            center.x() + x_m * self.pixels_per_meter,
            center.y() - y_m * self.pixels_per_meter,
        )

    def _draw_grid(self, painter: QtGui.QPainter) -> None:
        painter.setPen(QtGui.QPen(QtGui.QColor("#e0e3e8"), 1))
        step = 45
        for x in range(0, self.width(), step):
            painter.drawLine(x, 0, x, self.height())
        for y in range(0, self.height(), step):
            painter.drawLine(0, y, self.width(), y)
        origin = self._to_screen(0.0, 0.0)
        painter.setPen(QtGui.QPen(QtGui.QColor("#9aa3ad"), 1))
        painter.drawLine(0, int(origin.y()), self.width(), int(origin.y()))
        painter.drawLine(int(origin.x()), 0, int(origin.x()), self.height())

    def _draw_trail(self, painter: QtGui.QPainter) -> None:
        if len(self.twin.trail) < 2:
            return
        path = QtGui.QPainterPath(self._to_screen(
            self.twin.trail[0].x_m,
            self.twin.trail[0].y_m,
        ))
        for pose in self.twin.trail[1:]:
            path.lineTo(self._to_screen(pose.x_m, pose.y_m))
        painter.setPen(QtGui.QPen(QtGui.QColor("#1976d2"), 2))
        painter.drawPath(path)

    def _draw_robot(self, painter: QtGui.QPainter) -> None:
        pose = self.twin.pose
        length_m = 0.32
        width_m = 0.22
        body_points = [
            (length_m / 2.0, 0.0),
            (-length_m / 2.0, width_m / 2.0),
            (-length_m * 0.30, 0.0),
            (-length_m / 2.0, -width_m / 2.0),
        ]
        cos_yaw = math.cos(pose.yaw_rad)
        sin_yaw = math.sin(pose.yaw_rad)
        polygon = QtGui.QPolygonF()
        for x_body, y_body in body_points:
            x_world = pose.x_m + cos_yaw * x_body - sin_yaw * y_body
            y_world = pose.y_m + sin_yaw * x_body + cos_yaw * y_body
            polygon.append(self._to_screen(x_world, y_world))
        painter.setPen(QtGui.QPen(QtGui.QColor("#1f2933"), 2))
        painter.setBrush(QtGui.QBrush(QtGui.QColor("#43a047")))
        painter.drawPolygon(polygon)

        center = self._to_screen(pose.x_m, pose.y_m)
        nose = self._to_screen(
            pose.x_m + cos_yaw * 0.24,
            pose.y_m + sin_yaw * 0.24,
        )
        painter.setPen(QtGui.QPen(QtGui.QColor("#b71c1c"), 3))
        painter.drawLine(center, nose)

    def _draw_overlay(self, painter: QtGui.QPainter) -> None:
        painter.setPen(QtGui.QPen(QtGui.QColor("#263238"), 1))
        pose = self.twin.pose
        text = f"x={pose.x_m:.2f}m y={pose.y_m:.2f}m yaw={pose.yaw_rad:.2f}rad"
        painter.drawText(10, 20, text)


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("RobotCar 上位机")
        self.resize(1120, 820)
        self.status = GuiStatus()
        self.twin = RobotCarTwin()
        self.serial_thread: SerialThread | None = None
        self.status_labels: dict[str, QtWidgets.QLabel] = {}
        self.twin_labels: dict[str, QtWidgets.QLabel] = {}
        self._last_speed_sample: float | None = None
        self._build_ui()
        self._set_connected(False)

    def _build_ui(self) -> None:
        root = QtWidgets.QWidget()
        main = QtWidgets.QVBoxLayout(root)
        main.setContentsMargins(14, 14, 14, 14)
        main.setSpacing(10)
        self.setCentralWidget(root)

        main.addWidget(self._connection_group())
        main.addWidget(self._status_group())
        main.addWidget(self._twin_group(), 1)
        main.addWidget(self._control_group())
        main.addWidget(self._service_group())

        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(200)
        self.log.setMinimumHeight(110)
        main.addWidget(self.log)

        self.setStyleSheet(
            """
            QGroupBox { font-weight: 600; border: 1px solid #c8c8c8; border-radius: 6px;
                        margin-top: 8px; padding: 8px; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }
            QPushButton { min-height: 28px; padding: 4px 10px; }
            QPushButton#stopButton { background: #c62828; color: white; font-weight: 700; }
            QLabel[value=true] { font-family: monospace; }
            """
        )

    def _connection_group(self) -> QtWidgets.QGroupBox:
        group = QtWidgets.QGroupBox("连接")
        row = QtWidgets.QHBoxLayout(group)
        self.port_edit = QtWidgets.QLineEdit("/dev/ttyUSB0")
        self.baud_spin = QtWidgets.QSpinBox()
        self.baud_spin.setRange(9600, 1000000)
        self.baud_spin.setValue(115200)
        self.connect_button = QtWidgets.QPushButton("连接")
        self.connect_button.clicked.connect(self._toggle_connection)
        self.connection_label = QtWidgets.QLabel("未连接")
        row.addWidget(QtWidgets.QLabel("串口"))
        row.addWidget(self.port_edit, 2)
        row.addWidget(QtWidgets.QLabel("波特率"))
        row.addWidget(self.baud_spin)
        row.addWidget(self.connect_button)
        row.addWidget(self.connection_label, 1)
        return group

    def _status_group(self) -> QtWidgets.QGroupBox:
        group = QtWidgets.QGroupBox("运行状态")
        grid = QtWidgets.QGridLayout(group)
        rows = [
            ("version", "版本"),
            ("speed", "速度/电压"),
            ("motor", "电机 PWM"),
            ("encoder", "编码器"),
            ("attitude", "姿态"),
            ("car_type", "车型"),
            ("motor_pid", "电机 PID"),
            ("yaw_pid", "Yaw PID"),
            ("last", "最近数据"),
        ]
        for row, (key, title) in enumerate(rows):
            label = QtWidgets.QLabel("-")
            label.setProperty("value", True)
            label.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
            self.status_labels[key] = label
            grid.addWidget(QtWidgets.QLabel(title), row, 0)
            grid.addWidget(label, row, 1)
        grid.setColumnStretch(1, 1)
        return group

    def _twin_group(self) -> QtWidgets.QGroupBox:
        group = QtWidgets.QGroupBox("数字孪生")
        layout = QtWidgets.QHBoxLayout(group)
        self.twin_canvas = TwinCanvas(self.twin)
        layout.addWidget(self.twin_canvas, 1)

        side = QtWidgets.QVBoxLayout()
        labels = QtWidgets.QGridLayout()
        for row, (key, title) in enumerate(
            [
                ("pose", "位姿"),
                ("command", "命令"),
                ("feedback", "反馈"),
                ("trail", "轨迹点"),
            ]
        ):
            label = QtWidgets.QLabel("-")
            label.setProperty("value", True)
            label.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
            self.twin_labels[key] = label
            labels.addWidget(QtWidgets.QLabel(title), row, 0)
            labels.addWidget(label, row, 1)
        labels.setColumnStretch(1, 1)
        side.addLayout(labels)

        reset_pose = QtWidgets.QPushButton("重置原点")
        reset_pose.clicked.connect(self._reset_twin_pose)
        clear_trail = QtWidgets.QPushButton("清空轨迹")
        clear_trail.clicked.connect(self._clear_twin_trail)
        self.record_trail = QtWidgets.QCheckBox("记录轨迹")
        self.record_trail.setChecked(True)
        self.record_trail.toggled.connect(self._set_twin_recording)
        side.addWidget(reset_pose)
        side.addWidget(clear_trail)
        side.addWidget(self.record_trail)
        side.addStretch(1)
        layout.addLayout(side)
        self._update_twin_display()
        return group

    def _control_group(self) -> QtWidgets.QGroupBox:
        group = QtWidgets.QGroupBox("运动控制")
        layout = QtWidgets.QGridLayout(group)

        self.vx_spin = self._spin(-GUI_MOTION_LIMIT, GUI_MOTION_LIMIT, 100)
        self.vy_spin = self._spin(-GUI_MOTION_LIMIT, GUI_MOTION_LIMIT, 0)
        self.vz_spin = self._spin(-GUI_MOTION_LIMIT, GUI_MOTION_LIMIT, 0)
        self.motion_yaw_check = QtWidgets.QCheckBox("yaw-adjust")
        send_motion = QtWidgets.QPushButton("发送 Motion")
        send_motion.clicked.connect(self._send_motion)
        stop = QtWidgets.QPushButton("停车")
        stop.setObjectName("stopButton")
        stop.clicked.connect(self._send_stop)

        layout.addWidget(QtWidgets.QLabel("Vx"), 0, 0)
        layout.addWidget(self.vx_spin, 0, 1)
        layout.addWidget(QtWidgets.QLabel("Vy"), 0, 2)
        layout.addWidget(self.vy_spin, 0, 3)
        layout.addWidget(QtWidgets.QLabel("Vz"), 0, 4)
        layout.addWidget(self.vz_spin, 0, 5)
        layout.addWidget(self.motion_yaw_check, 0, 6)
        layout.addWidget(send_motion, 0, 7)
        layout.addWidget(stop, 0, 8)

        self.car_run_speed = self._spin(0, GUI_CAR_RUN_SPEED_LIMIT, 20)
        self.car_run_yaw_check = QtWidgets.QCheckBox("yaw-adjust")
        layout.addWidget(QtWidgets.QLabel("CAR_RUN 速度"), 1, 0)
        layout.addWidget(self.car_run_speed, 1, 1)
        layout.addWidget(self.car_run_yaw_check, 1, 2)
        for column, (title, state) in enumerate(
            [
                ("前进", "run"),
                ("后退", "back"),
                ("左移", "left"),
                ("右移", "right"),
                ("左旋", "spin-left"),
                ("右旋", "spin-right"),
                ("刹车", "brake"),
            ],
            start=3,
        ):
            button = QtWidgets.QPushButton(title)
            button.clicked.connect(lambda _checked=False, s=state: self._send_car_run(s))
            layout.addWidget(button, 1, column)

        return group

    def _service_group(self) -> QtWidgets.QGroupBox:
        group = QtWidgets.QGroupBox("调试与参数")
        layout = QtWidgets.QGridLayout(group)

        clear_yaw = QtWidgets.QPushButton("清零 Yaw")
        clear_yaw.clicked.connect(lambda: self._send_frame(build_gui_clear_yaw(), "clear yaw"))
        beep = QtWidgets.QPushButton("蜂鸣 100 ms")
        beep.clicked.connect(lambda: self._send_frame(build_gui_beep(100), "beep"))
        self.oled_combo = QtWidgets.QComboBox()
        for title, flag in (
            ("清屏", 0),
            ("IMU/YAW", 1),
            ("电压", 2),
            ("电机 PWM", 3),
            ("舵机占位", 4),
        ):
            self.oled_combo.addItem(title, flag)
        oled_button = QtWidgets.QPushButton("切换 OLED")
        oled_button.clicked.connect(self._send_oled)

        layout.addWidget(clear_yaw, 0, 0)
        layout.addWidget(beep, 0, 1)
        layout.addWidget(self.oled_combo, 0, 2)
        layout.addWidget(oled_button, 0, 3)

        self.pid_target = QtWidgets.QComboBox()
        self.pid_target.addItem("电机", "motor")
        self.pid_target.addItem("Yaw", "yaw")
        self.kp_spin = self._double_spin(1.0)
        self.ki_spin = self._double_spin(0.02)
        self.kd_spin = self._double_spin(0.1)
        self.pid_save = QtWidgets.QCheckBox("保存")
        pid_button = QtWidgets.QPushButton("设置 PID")
        pid_button.clicked.connect(self._send_pid)

        layout.addWidget(QtWidgets.QLabel("PID"), 1, 0)
        layout.addWidget(self.pid_target, 1, 1)
        layout.addWidget(QtWidgets.QLabel("Kp"), 1, 2)
        layout.addWidget(self.kp_spin, 1, 3)
        layout.addWidget(QtWidgets.QLabel("Ki"), 1, 4)
        layout.addWidget(self.ki_spin, 1, 5)
        layout.addWidget(QtWidgets.QLabel("Kd"), 1, 6)
        layout.addWidget(self.kd_spin, 1, 7)
        layout.addWidget(self.pid_save, 1, 8)
        layout.addWidget(pid_button, 1, 9)
        return group

    def _spin(self, low: int, high: int, value: int) -> QtWidgets.QSpinBox:
        spin = QtWidgets.QSpinBox()
        spin.setRange(low, high)
        spin.setValue(value)
        return spin

    def _double_spin(self, value: float) -> QtWidgets.QDoubleSpinBox:
        spin = QtWidgets.QDoubleSpinBox()
        spin.setRange(0.0, 10.0)
        spin.setDecimals(3)
        spin.setSingleStep(0.01)
        spin.setValue(value)
        return spin

    def _toggle_connection(self) -> None:
        if self.serial_thread and self.serial_thread.isRunning():
            self._disconnect()
            return
        self.serial_thread = SerialThread(
            self.port_edit.text().strip() or "/dev/ttyUSB0",
            self.baud_spin.value(),
        )
        self.serial_thread.reply_received.connect(self._on_reply)
        self.serial_thread.message.connect(self._log)
        self.serial_thread.connection_changed.connect(self._set_connected)
        self.serial_thread.start()
        self.connect_button.setEnabled(False)
        self.connection_label.setText("连接中")

    def _disconnect(self) -> None:
        if self.serial_thread is None:
            return
        self.serial_thread.stop_thread()
        self.serial_thread.wait(1000)
        self.serial_thread = None
        self._set_connected(False)

    def _set_connected(self, connected: bool) -> None:
        self.connect_button.setEnabled(True)
        self.connect_button.setText("断开" if connected else "连接")
        self.connection_label.setText("已连接" if connected else "未连接")
        self.port_edit.setEnabled(not connected)
        self.baud_spin.setEnabled(not connected)

    def _send_frame(self, frame: bytes, label: str) -> bool:
        if not self.serial_thread or not self.serial_thread.isRunning():
            self._log("not connected")
            return False
        self.serial_thread.send_frame(frame)
        self._log(f"sent {label}")
        return True

    def _send_motion(self) -> None:
        vx = self.vx_spin.value()
        vy = self.vy_spin.value()
        vz = self.vz_spin.value()
        yaw_adjust = self.motion_yaw_check.isChecked()
        try:
            frame = build_gui_motion(vx, vy, vz, yaw_adjust)
        except GuiInputError as exc:
            self._log(str(exc))
            return
        if self._send_frame(frame, "motion"):
            self.twin.set_motion_command(vx, vy, vz, yaw_adjust)
            self._update_twin_display()

    def _send_car_run(self, state: str) -> None:
        speed = self.car_run_speed.value()
        yaw_adjust = self.car_run_yaw_check.isChecked()
        try:
            frame = build_gui_car_run(state, speed, yaw_adjust)
        except GuiInputError as exc:
            self._log(str(exc))
            return
        if self._send_frame(frame, f"car-run {state}"):
            self.twin.set_car_run_command(state, speed, yaw_adjust)
            self._update_twin_display()

    def _send_stop(self) -> None:
        if self._send_frame(build_gui_stop(), "stop"):
            self.twin.set_idle_command()
            self._update_twin_display()

    def _send_oled(self) -> None:
        flag = int(self.oled_combo.currentData())
        try:
            frame = build_gui_oled(flag)
        except GuiInputError as exc:
            self._log(str(exc))
            return
        self._send_frame(frame, f"oled {flag}")

    def _send_pid(self) -> None:
        try:
            frame = build_gui_pid(
                str(self.pid_target.currentData()),
                self.kp_spin.value(),
                self.ki_spin.value(),
                self.kd_spin.value(),
                save=self.pid_save.isChecked(),
            )
        except GuiInputError as exc:
            self._log(str(exc))
            return
        self._send_frame(frame, "pid")

    def _on_reply(self, reply: dict[str, object]) -> None:
        self.status.update(reply)
        dt_s = 0.0
        if reply.get("name") == "speed":
            now = time.monotonic()
            if self._last_speed_sample is not None:
                dt_s = max(0.0, min(1.0, now - self._last_speed_sample))
            self._last_speed_sample = now
        self.twin.apply_reply(reply, dt_s=dt_s)
        self.status_labels["version"].setText(self.status.version)
        self.status_labels["speed"].setText(self.status.speed)
        self.status_labels["motor"].setText(self.status.motor)
        self.status_labels["encoder"].setText(self.status.encoder)
        self.status_labels["attitude"].setText(self.status.attitude)
        self.status_labels["car_type"].setText(self.status.car_type)
        self.status_labels["motor_pid"].setText(self.status.motor_pid)
        self.status_labels["yaw_pid"].setText(self.status.yaw_pid)
        self.status_labels["last"].setText(self.status.last)
        self._update_twin_display()

    def _reset_twin_pose(self) -> None:
        self.twin.reset_pose()
        self._last_speed_sample = None
        self._update_twin_display()

    def _clear_twin_trail(self) -> None:
        self.twin.clear_trail()
        self._update_twin_display()

    def _set_twin_recording(self, enabled: bool) -> None:
        self.twin.recording = enabled
        self._update_twin_display()

    def _update_twin_display(self) -> None:
        pose = self.twin.pose
        telemetry = self.twin.telemetry
        command = self.twin.command
        self.twin_labels["pose"].setText(
            f"x {pose.x_m:.3f} m  y {pose.y_m:.3f} m  yaw {pose.yaw_rad:.3f}"
        )
        self.twin_labels["command"].setText(
            f"{command.mode} {command.value} yaw-adjust={int(command.yaw_adjust)}"
        )
        self.twin_labels["feedback"].setText(
            f"vx {telemetry.vx} vy {telemetry.vy} vz {telemetry.vz} "
            f"bat {telemetry.voltage_v:.1f} V"
        )
        self.twin_labels["trail"].setText(
            f"{len(self.twin.trail)} recording={int(self.twin.recording)}"
        )
        self.twin_canvas.update()

    def _log(self, text: str) -> None:
        self.log.appendPlainText(time.strftime("%H:%M:%S ") + text)

    def closeEvent(self, event) -> None:  # noqa: N802 - Qt override.
        self._disconnect()
        super().closeEvent(event)


def main() -> int:
    app = QtWidgets.QApplication(sys.argv)
    window = MainWindow()
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
