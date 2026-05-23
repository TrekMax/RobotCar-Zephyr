# PWM 舵机接入计划

## 目标

恢复 4 路 PWM 舵机控制能力，兼容旧协议 `FUNC_PWM_SERVO=0x03` 和 `FUNC_PWM_SERVO_ALL=0x04`。硬件引脚按原固件映射：J1=PC3、J2=PC2、J3=PC1、J4=PC0。

## 方案

- 继续复用平台无关 `app/core/pwm_servo`，角度范围 `0..180`，默认 `90` 度。
- 在板级 DTS 增加 4 个 GPIO 输出节点和 `pwm-servo1..4` alias。
- 新增 `src/robotcar_pwm_servo.c` Zephyr 适配层，初始化 PC0-PC3 为低电平输出。
- 使用独立低优先级线程生成 20 ms 软件 PWM 周期：每周期拉高所有通道，再按 `pulse_ticks * 10 us` 分别拉低。
- 主命令路径只更新缓存角度，不在串口处理回调内 busy wait，避免阻塞协议接收。
- 上位机增加 `pwm-servo --index --angle` 和 `pwm-servo-all --j1 --j2 --j3 --j4`，用于 smoke test。

## 风险与边界

| 风险 | 优先级 | 处理 |
| --- | --- | --- |
| 软件 PWM 抖动影响舵机 | P1 | 使用独立线程和 `k_busy_wait()` 生成高电平窗口，主循环保持更高优先级 |
| 线程忙等占用 CPU | P1 | 每 20 ms 最多忙等约 2.5 ms，后续如影响闭环再迁移到硬件定时器 |
| 无舵机实物验证 | P2 | 本阶段验证构建、命令链路和引脚映射；实物角度需后续接舵机确认 |

## 测试计划

- Python 源码测试覆盖 DTS 引脚、CMake 源文件、IO 回调接线和 host 构帧。
- `python3 -m unittest discover -s tools/tests -v`。
- `west build -p always -b robotcar_stm32f103rc . -d build/robotcar`。
- 烧录后发送 `pwm-servo`、`pwm-servo-all` 和 `params`，确认固件继续响应。

## 执行记录

### 2026-05-23

- 已完成 Zephyr 适配层和上位机命令接入，旧协议单路 ID 按 `1..4` 下发，固件内部映射为 `0..3` 通道。
- `python3 -m unittest discover -s tools/tests -v`：83 个测试通过。
- `west build -p always -b native_sim tests/command_service -d build/tests/command_service` 和 `west build -t run -d build/tests/command_service`：14 个命令服务测试通过。
- `west build -p always -b robotcar_stm32f103rc . -d build/robotcar`：Flash 68768 B / 250 KiB，RAM 8948 B / 48 KiB。
- `st-info --probe` 识别 ST-LINK V2J43S28 和 STM32F1xx_HD；`st-flash --connect-under-reset --reset --format=ihex write build/robotcar/zephyr/zephyr.hex` 烧录并校验通过。
- `/dev/ttyUSB0` 实测：`version` 返回 `V3.5`，`pwm-servo --index 1 --angle 90` 发送 `FF FC 05 03 01 5A 63`，`pwm-servo-all --j1 90 --j2 90 --j3 90 --j4 90` 发送 `FF FC 07 04 5A 5A 5A 5A 73`，`params` 正常返回默认参数。
- 本次未接入实物 PWM 舵机，角度、抖动和负载下稳定性仍需用舵机或示波器确认。
