# Yaw-Adjust 闭环修正计划

## 背景

旧协议 `FUNC_MOTION` 和 `FUNC_CAR_RUN` 的 `flag bit7` 表示启用偏航角修正。当前 Zephyr 命令服务能解析该标志，但 IO 层在 `set_motion()` 中直接忽略，导致上位机请求直行纠偏时没有闭环效果。

## 目标

- 在 Zephyr 闭环控制周期内实现 yaw-adjust 修正。
- 复用现有 `yaw_pid` 参数和 IMU 姿态估算结果。
- 保持算法在 `control_service` 中平台无关，Zephyr IO 只负责传入当前 yaw。

## 方案

- `set_motion(..., yaw_adjust=true)` 且目标为非零、非旋转运动时，记录当前 yaw 为目标角并开启 yaw-adjust。
- 每个 10 ms 控制周期读取 `report_snapshot.attitude.yaw_z10000`，换算为弧度后调用控制服务更新轮速目标。
- yaw PID 使用旧固件语义：`error = target_yaw - current_yaw`，输出限幅为 `±PI/6`；输出乘以当前水平运动速度作为左右轮目标差分。
- 麦轮、Sunrise 和四轮使用同一差分方向：左侧目标减去 offset，右侧目标加上 offset；Ackerman 首版不启用 yaw-adjust，避免和转向舵机控制耦合。
- 停车、开环电机、复位、旋转运动或 `yaw_adjust=false` 时关闭 yaw-adjust 并恢复普通轮速目标。

## 风险与控制

- P0：纠偏会改变闭环轮速目标，验证必须低速、短时、车轮悬空，并在命令后立即停车。
- P1：当前 yaw 来源是轻量互补估算器，未接磁力计，长期 yaw 会漂移；本阶段只保证短时纠偏链路。
- P1：旧固件未对 Sunrise 明确启用 yaw 修正；本项目当前将 Sunrise 视为麦轮车型，为满足现有底盘直行纠偏需求启用。
- P2：Ackerman yaw-adjust 需要结合前轮舵机转向策略，暂不纳入本阶段。

## 测试计划

- `tests/control_service` 覆盖 yaw PID 初始化、目标锁定、左右轮目标差分、输出限幅、旋转运动禁用。
- Python 源码测试覆盖 Zephyr IO 使用 `yaw_adjust` 参数、调用 `robotcar_control_service_set_yaw_adjust()` 和 `robotcar_control_service_update_yaw_adjust()`。
- 运行 `python3 -m unittest discover -s tools/tests -v`。
- 运行 `west build -p always -b native_sim tests/control_service -d build/tests/control_service` 和 `west build -t run -d build/tests/control_service`。
- 目标板构建、烧录后执行 `clear-yaw`、低速 `motion --vx 100 --vy 0 --vz 0 --yaw-adjust`、`motor-state`、`stop` 回归。

## 执行记录

- 2026-05-23：已按 TDD 增加 `tests/control_service` 和 `tools/tests/test_zephyr_io_source.py`，覆盖 yaw PID 初始化、目标差分、限幅、旋转/Ackerman 禁用和 Zephyr IO 接入。
- 2026-05-23：已在 `control_service` 实现 yaw PID、基础轮速目标缓存和每周期纠偏更新；Zephyr IO 已在运动命令下发时锁定当前 yaw，并在 10 ms 闭环周期调用更新。
- 2026-05-23：`python3 -m unittest discover -s tools/tests -v` 通过 98 项测试；`native_sim` control_service 通过 8 项测试。
- 2026-05-23：STM32F103RC 构建通过，资源占用 Flash 74844 B / 250 KiB，RAM 9780 B / 48 KiB，并已烧录到目标板。
- 2026-05-23：USART1 回归通过，`clear-yaw` 后 `attitude-state` 返回 yaw 接近 0；低速 `motion --vx 100 --vy 0 --vz 0 --yaw-adjust` 可进入闭环输出，`stop` 后四路 PWM 回零。
