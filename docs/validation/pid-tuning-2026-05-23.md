# PID 调参验证记录

## 条件

- 日期：2026-05-23
- 硬件：Rosmaster Sunrise 车型，ST-LINK 可识别，车轮悬空
- 固件：Zephyr `V3.5`
- 命令：`motion-trace --vx 100 --vy 0 --vz 0 --duration 1.2 --interval 0.2`

## 结论

默认 Sunrise 电机 PID 调整为 `kp=1.0, ki=0.02, kd=0.1`。闭环控制增加目标方向限幅：目标轮速非零时，不允许 PID 输出反向 PWM；目标为零时输出 0。该策略避免小幅反向修正经过死区补偿后变成约 `-2000` 的反向脉冲。

## 对比摘要

| CSV | 参数 | 平均 vx | 最大 abs(vy) | 最大 abs(vz) | 反向 PWM |
| --- | --- | ---: | ---: | ---: | ---: |
| `pid_trace_default.csv` | `1.5/0.08/0.5`，未限制反向 | 74.0 | 24 | 102 | 12 |
| `pid_trace_motor_080_002_010.csv` | `0.8/0.02/0.1`，未限制反向 | 92.8 | 29 | 34 | 0 |
| `pid_trace_clamped_motor_100_002_010.csv` | `1.0/0.02/0.1`，限制反向 | 93.5 | 14 | 34 | 0 |
| `pid_trace_final_default_100_002_010.csv` | 烧录后默认 `1.0/0.02/0.1` | 87.2 | 19 | 68 | 0 |

## 复验结果

- `params` 返回：`car_type value=6`，`motor_pid kp=1.000 ki=0.020 kd=0.100`。
- `motion-trace` 结束后 `motor-state` 返回 `[0, 0, 0, 0]`。
- 悬空测试无法完全代表落地负载表现；落地低速直线、横移和旋转仍需继续采集。
