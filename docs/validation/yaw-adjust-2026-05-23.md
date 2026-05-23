# Yaw-Adjust 验证记录

## 固件版本

- 日期：2026-05-23
- 目标板：RobotCar STM32F103RC
- 功能范围：`FUNC_MOTION` / `FUNC_CAR_RUN` 的 `flag bit7` 偏航闭环修正

## 自动化验证

```sh
python3 -m unittest discover -s tools/tests -v
/home/trekmax/zephyrproject/.venv/bin/west build -p always -b native_sim tests/control_service -d build/tests/control_service
/home/trekmax/zephyrproject/.venv/bin/west build -t run -d build/tests/control_service
/home/trekmax/zephyrproject/.venv/bin/west build -b robotcar_stm32f103rc . -d build/robotcar
```

- Python 测试：98 项通过。
- `native_sim` control_service：8 项通过。
- STM32F103RC 构建通过，资源占用 Flash 74844 B / 250 KiB，RAM 9780 B / 48 KiB。

## 硬件验证

```sh
st-info --probe
st-flash --connect-under-reset --reset --format=ihex write build/robotcar/zephyr/zephyr.hex
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 version
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 params
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 clear-yaw
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 attitude-state
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 motion --vx 100 --vy 0 --vz 0 --yaw-adjust
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 motor-state
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 stop
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 motor-state
```

- ST-LINK 可识别目标芯片，固件写入 74844 字节并校验成功。
- `version` 返回 `V3.5`，`params` 返回车型 `6`、motor/yaw PID 和运行状态。
- `clear-yaw` 后 `attitude-state` 返回 `yaw=0.0007`。
- 低速 `motion --vx 100 --vy 0 --vz 0 --yaw-adjust` 后 `motor-state` 返回 `[0, 2050, 0, 0]`，说明带 yaw-adjust 的闭环运动路径可运行。
- `stop` 后 `motor-state` 返回 `[0, 0, 0, 0]`。

## 剩余风险

- 本次只验证了短时低速链路，未通过人为扰动 yaw 或地面直行测试量化纠偏效果。
- 当前 yaw 无磁力计校正，长时间运行会漂移；后续需要接入磁力计或 DMP 后再做长距离直线测试。
- Ackerman 车型暂不启用 yaw-adjust，后续需要单独设计与前轮舵机联动的修正策略。
