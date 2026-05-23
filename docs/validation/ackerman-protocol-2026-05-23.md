# 阿克曼协议验证记录

## 固件版本

- 日期：2026-05-23
- 目标板：RobotCar STM32F103RC
- 功能范围：`FUNC_AKM_DEF_ANGLE=0x30`、`FUNC_AKM_STEER_ANGLE=0x31`、J1 PWM 转向舵机映射、主机调试命令

## 自动化验证

```sh
python3 -m unittest discover -s tools/tests -v
/home/trekmax/zephyrproject/.venv/bin/west build -p always -b native_sim tests/command_service -d build/tests/command_service
/home/trekmax/zephyrproject/.venv/bin/west build -t run -d build/tests/command_service
/home/trekmax/zephyrproject/.venv/bin/west build -b robotcar_stm32f103rc . -d build/robotcar
```

- Python 测试：93 项通过。
- `native_sim` command_service：17 项通过。
- STM32F103RC 构建通过，资源占用 Flash 73736 B / 250 KiB，RAM 9716 B / 48 KiB。

## 硬件验证

```sh
st-info --probe
st-flash --connect-under-reset --reset --format=ihex write build/robotcar/zephyr/zephyr.hex
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 version
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 params
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 ackerman-steer --angle 0
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 motor-state
```

- ST-LINK 可识别目标芯片，固件烧录和校验成功。
- `version` 返回 `V3.5`。
- `params` 返回默认角 `ackerman_default id=1 angle=90`，并保留车型、PID、CAN 蜂鸣、OLED 和测试模式状态。
- `ackerman-steer --angle 0` 下发成功。
- `motor-state` 返回四路 PWM 为 0。

## 剩余风险

- 当前验证底盘不是 Ackerman，未验证 J1 舵机实际角度、方向和机械零位。
- `id=0x81` 随车转向需要在 Ackerman 车型和真实转向机构上验证低速安全性。
