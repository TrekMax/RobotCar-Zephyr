# Host Tool Commands

## 单元测试

```sh
python3 -m unittest discover -s tools/tests -v
```

## 串口调试

默认使用 `/dev/ttyUSB0`、`115200 8N1`：

```sh
python3 tools/robotcar_host.py monitor
python3 tools/robotcar_host.py version
python3 tools/robotcar_host.py params
python3 tools/robotcar_host.py status
python3 tools/robotcar_host.py imu-state
python3 tools/robotcar_host.py attitude-state
python3 tools/robotcar_host.py clear-yaw
python3 tools/robotcar_host.py reset-flash
python3 tools/robotcar_host.py pwm-servo --index 1 --angle 90
python3 tools/robotcar_host.py pwm-servo-all --j1 90 --j2 90 --j3 90 --j4 90
python3 tools/robotcar_host.py auto-report off
python3 tools/robotcar_host.py rgb --index all --red 0 --green 20 --blue 0
python3 tools/robotcar_host.py oled --flag 2
python3 tools/robotcar_host.py car-run run --speed 20
python3 tools/robotcar_host.py motion --vx 100 --vy 0 --vz 0
python3 tools/robotcar_host.py motion --vx 100 --vy 0 --vz 0 --yaw-adjust
python3 tools/robotcar_host.py stop
```

如果系统没有 `pyserial`，需要先安装 Python 串口依赖。

## PyQt6 GUI

图形上位机入口：

```sh
/home/trekmax/zephyrproject/.venv/bin/python -m pip install PyQt6 pyserial
/home/trekmax/zephyrproject/.venv/bin/python tools/robotcar_gui.py
```

GUI 会独占串口，连接后先发送停车命令，并周期读取版本、速度/电压、电机 PWM、编码器和姿态。运行 GUI 时不要并行运行 `picocom`、`monitor` 或其他串口程序。

GUI 数字孪生视图会根据速度反馈和 yaw 估算 2D 位姿与轨迹，仅用于调试观察。悬空测试时轨迹不代表真实地面位移；地面测试后应根据实测距离校准速度缩放。

## 硬件验收顺序

串口命令必须串行执行，不能同时运行多个 monitor/request 进程：

```sh
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 version
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 params
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 imu-state
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 attitude-state
python3 tools/robotcar_host.py --port /dev/ttyUSB0 clear-yaw
python3 tools/robotcar_host.py --port /dev/ttyUSB0 reset-flash
python3 tools/robotcar_host.py --port /dev/ttyUSB0 pwm-servo --index 1 --angle 90
python3 tools/robotcar_host.py --port /dev/ttyUSB0 pwm-servo-all --j1 90 --j2 90 --j3 90 --j4 90
python3 tools/robotcar_host.py --port /dev/ttyUSB0 motion --vx 123 --vy -45 --vz 67
python3 tools/robotcar_host.py --port /dev/ttyUSB0 motion --vx 100 --vy 0 --vz 0 --yaw-adjust
python3 tools/robotcar_host.py --port /dev/ttyUSB0 car-run run --speed 20
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 request --func 0x0a
python3 tools/robotcar_host.py --port /dev/ttyUSB0 motor --m1 0 --m2 0 --m3 0 --m4 0
python3 tools/robotcar_host.py --port /dev/ttyUSB0 stop
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 request --func 0x0a
python3 tools/robotcar_host.py --port /dev/ttyUSB0 oled --flag 2
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 request --func 0x70
python3 tools/robotcar_host.py --port /dev/ttyUSB0 auto-report off
python3 tools/robotcar_host.py --port /dev/ttyUSB0 auto-report on
```

期望结果：版本返回 `V3.5`；params 返回车型、motor/yaw PID 和运行状态；imu-state 返回 ICM20948 raw 或在未识别 IMU 时超时；attitude-state 返回估算姿态，clear-yaw 后 yaw 接近 0；motion 后 speed 上报与命令一致；stop 后 speed 为 0；OLED flag 可读回；auto-report off 后 monitor 无周期输出，on 后恢复。

非零 `motor` 命令只允许在车轮悬空、确认电机方向和具备断电/急停条件时执行。
