# 阿克曼协议兼容计划

## 目标

补齐旧协议中阿克曼车型相关的 `FUNC_AKM_DEF_ANGLE=0x30` 和 `FUNC_AKM_STEER_ANGLE=0x31`。默认转向角可运行时设置并按需保存，前轮转向通过 PWM 舵机 J1 输出，Ackerman 运动命令也应同步驱动前轮舵机。

## 方案

- `0x30` payload 兼容旧格式：`id angle state`。仅 `id=1` 生效，`angle` 范围 `0..180`。`state=0x5F` 时保存到 NVS，其余情况只改运行时设置。
- `0x31` payload 兼容旧格式：`id angle`。`id=1` 只转向；`id=0x81` 在转向同时复用当前 Ackerman 运动速度重新计算左右后轮目标。
- 命令服务新增 Ackerman IO 回调，避免直接依赖 Zephyr PWM 适配层。
- Zephyr IO 层将转向角限制到 `[-45, 45]`，输出舵机角度为 `ackerman_default_angle + steering_angle`，再限制到 `0..180`。
- Ackerman 车型的 `motion` / SBUS 运动命令通过核心运动学计算 steering angle 后，同步更新 J1 舵机。
- 请求 `0x30` 时返回 `id=1, angle=<default>`，用于上位机读取当前默认角。

## 边界

- 当前板卡实测车型为 Sunrise，本阶段主要补齐协议兼容和 Ackerman 分支逻辑；实际阿克曼底盘转向角需要对应车型硬件验证。
- `id=0x81` 的随车转向只在当前有非零 Ackerman 运动命令时更新后轮目标；静止时等价于只转向。

## 测试计划

- `tests/command_service` 覆盖默认角设置、保存、非法角度拒绝和转向回调。
- Python 源码测试覆盖 IO 层 Ackerman 转向接入、默认角请求返回和主机工具命令。
- `python3 -m unittest discover -s tools/tests -v`。
- `/home/trekmax/zephyrproject/.venv/bin/west build -p always -b native_sim tests/command_service -d build/tests/command_service` 和 `west build -t run -d build/tests/command_service`。
- `/home/trekmax/zephyrproject/.venv/bin/west build -b robotcar_stm32f103rc . -d build/robotcar`，烧录后做 USART1 回归。

## 执行记录

- 2026-05-23：已按 TDD 补充 `tests/command_service`、`tools/tests/test_zephyr_io_source.py` 和 `tools/tests/test_robotcar_host.py`，覆盖默认角设置、非法角拒绝、转向回调、J1 舵机映射和主机命令。
- 2026-05-23：已实现 `0x30` 默认角下发/读取、`0x31` 转向下发、Ackerman `motion` 同步转向和 `ackerman_default_angle` 运行时/NVS 设置。
- 2026-05-23：`python3 -m unittest discover -s tools/tests -v` 通过 93 项测试；`native_sim` command_service 通过 17 项测试。
- 2026-05-23：STM32F103RC 构建通过，资源占用 Flash 73736 B / 250 KiB，RAM 9716 B / 48 KiB，并已烧录到目标板。
- 2026-05-23：USART1 回归通过，`params` 可读取 `ackerman_default id=1 angle=90`，`ackerman-steer --angle 0` 可成功下发，`motor-state` 返回四路 0。

## 剩余风险

- 当前实测底盘为 Sunrise，不是 Ackerman；J1 舵机实际方向、机械零位和随车转向效果仍需在 Ackerman 底盘上验证。
- `id=0x81` 随车转向沿用当前运动命令重新计算，若上位机在静止状态下下发，仅更新舵机角度，不主动启动车轮。
