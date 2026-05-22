# 编码器与闭环控制计划

## 目标

在当前四路电机开环 PWM 已验收通过的基础上，接入四路正交编码器，恢复 10 ms 速度闭环，并让上位机能查询编码器累计值、车体速度和当前 PWM 输出。

## 硬件映射

| 逻辑电机 | 编码器定时器 | 引脚 | Zephyr 节点 |
| --- | --- | --- | --- |
| M1 | TIM2 remap1 | PA15, PB3 | `encoder-m1` |
| M2 | TIM4 | PB6, PB7 | `encoder-m2` |
| M3 | TIM5 | PA0, PA1 | `encoder-m3` |
| M4 | TIM3 | PA6, PA7 | `encoder-m4` |

TIM2 使用 PA15/PB3，板级 DTS 必须配置 `swj-cfg = "jtag-disable"`，释放 JTAG 引脚但保留 SWD 调试/烧录能力。所有编码器使用 `st,encoder-mode = <3>`，对应旧固件的 `TIM_EncoderMode_TI12`。

## 软件设计

- `app/core/encoder` 负责平台无关的计数差分、16 位回绕处理、车型相关方向修正、累计值和最近 10 ms 增量。
- Zephyr 适配层通过 `st,stm32-qdec` 读取 raw counter，不直接把 raw counter 暴露给业务层。
- `robotcar_zephyr_io_tick_10ms()` 每 10 ms 读取编码器，更新 `report_snapshot.encoder` 和实际车体速度。
- `FUNC_MOTION` 进入闭环模式：计算四轮目标速度，PID 输出原始 PWM，再叠加当前车型死区补偿后驱动电机。
- `FUNC_MOTOR` 保持开环调试模式，并关闭闭环输出，避免两个控制源抢占 PWM。
- `FUNC_RESET_STATE` 清零目标、PID、PWM 和闭环状态。

## 上位机命令

- `encoder-state`：请求 `FUNC_REPORT_ENCODER`，显示四路累计编码器计数。
- `speed-state`：请求 `FUNC_REPORT_SPEED`，显示实际车体速度和电压。
- `motor-state`：继续显示当前输出到电机的四路 PWM 计数。

## 验收流程

1. 烧录后查询 `encoder-state`，静止时计数稳定。
2. 依次发送 M1-M4 开环短脉冲，确认对应编码器计数变化且其他通道不串扰。
3. 发送小速度 `motion --vx 100 --vy 0 --vz 0`，确认闭环 PWM 非零、速度反馈变化、`stop` 后 PWM 回 0。
4. 若某路方向相反，只调整 `app/core/encoder` 的方向表，不改电机 PWM 通道映射。
