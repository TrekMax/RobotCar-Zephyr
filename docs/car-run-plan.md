# CAR_RUN 兼容计划

## 背景

旧上位机使用 `FUNC_CAR_RUN=0x11` 下发“运动状态 + 速度 + 偏航校正位”。当前 Zephyr 命令服务能解析该帧，但 IO 层只打印日志，不会驱动闭环运动，影响旧上位机控制兼容性。

## 目标

- 补齐 `CAR_RUN` 到现有 `motion` 控制链路的映射。
- 保持映射逻辑平台无关，便于 `native_sim` 单元测试。
- 为主机工具增加 `car-run` 命令，便于现场用旧协议入口验证。

## 映射方案

- 协议速度按旧固件规则先乘以 10，再生成 `robotcar_motion_command`。
- 麦轮、Sunrise：前进/后退映射 `vx`，左/右平移映射 `vy`，原地旋转映射 `vz=±speed*5`。
- 四轮：前进/后退映射 `vx`，左/右转弯映射 `vx=speed/2`、`vz=±speed*2`，原地旋转映射 `vz=±speed*5`。
- 阿克曼：前进/后退映射 `vx` 且保持当前转向，左/右转向映射 `vy=±25`，急转映射 `vy=±45`。
- `STOP`、`BRAKE` 和非法状态输出零运动；未知车型返回错误并不驱动电机。

## 风险与控制

- P0：非零 `CAR_RUN` 会直接启动车轮。验证时必须低速、短时、车轮悬空，并在命令后立即停车。
- P1：偏航校正位当前进入 `set_motion` 但 Zephyr 闭环尚未实现 yaw PID 修正，本阶段只保持参数传递，不扩展控制算法。
- P1：阿克曼真实转向方向仍依赖机械装配，继续保留实车验证项。

## 测试计划

- `tests/motion` 增加状态到运动命令映射测试，覆盖 Sunrise、四轮、阿克曼、非法状态。
- `tools/tests/test_robotcar_host.py` 覆盖 `car-run` 打包、参数校验和 CLI 注册。
- `tools/tests/test_zephyr_io_source.py` 覆盖 Zephyr IO 不再仅打印 `CAR_RUN`，而是调用平台无关映射并复用 `set_motion`。
- 运行 `python3 -m unittest discover -s tools/tests -v`、`west build -p always -b native_sim tests/motion -d build/tests/motion`、`west build -t run -d build/tests/motion`。
- 目标板构建、烧录后先做 `version`、`car-run stop`、`motor-state` 回归；非零运动只在车轮悬空时低速短时验证。

## 执行记录

- 2026-05-23：已按 TDD 提交失败测试，覆盖核心映射、主机命令和 Zephyr IO 接入。
- 2026-05-23：已实现 `robotcar_motion_command_from_state()`，并将 Zephyr `set_car_run` 接入现有 `set_motion` 闭环控制路径。
- 2026-05-23：已为 `tools/robotcar_host.py` 增加 `car-run` 命令，支持 `stop/run/back/left/right/spin-left/spin-right/brake` 和 `--yaw-adjust`。
- 2026-05-23：Python 测试 97 项通过，`native_sim` motion 测试 10 项通过。
- 2026-05-23：STM32F103RC 构建通过，资源占用 Flash 74048 B / 250 KiB，RAM 9716 B / 48 KiB；烧录后 USART1 `version`、`params`、`car-run stop`、`motor-state`、低速 `car-run run --speed 20` 和 `stop` 回归通过。
