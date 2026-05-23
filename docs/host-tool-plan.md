# 上位机调试工具需求与执行计划

## 背景

上位机通过 USART1 与固件通信，数据格式为旧固件兼容二进制协议包。该串口已配置为纯协议通道，不再输出 Zephyr 启动文本；不要用文本终端判断自动上报内容是否乱码，上位机必须按 `FF FB len func payload checksum` 解析返回包。

## 第一阶段：CLI 调试工具

目标是在 `tools/robotcar_host.py` 提供可脚本化命令：

- `monitor`：持续解析并打印自动上报帧。
- `version`：请求固件版本。
- `status`：短时间内请求版本、速度和编码器。
- `auto-report on|off`：开关自动上报，可选保存。
- `motion --vx --vy --vz`：发送 `FUNC_MOTION` 控制命令。
- `pid motor|yaw --kp --ki --kd`：设置运行时电机或偏航 PID，确认稳定后可加 `--save` 持久化。
- `reset-flash`：发送 `FUNC_RESET_FLASH` 和 `SAVE_VERIFY=0x5F`，删除固件中持久化保存的设置。
- `motor --m1 --m2 --m3 --m4`：发送四路开环电机百分比。
- `motor-state`：读取固件当前四路 PWM 命令，排查上位机命令链路。
- `encoder-state`：读取四路编码器累计计数。
- `speed-state`：读取编码器估算出的车体速度快照。
- `motion-trace --vx --vy --vz --duration --interval [--output trace.csv]`：周期刷新运动命令并采集速度、PWM、编码器 CSV，用于闭环调参。
- `stop`：发送 `FUNC_RESET_STATE` 急停/复位状态。
- `beep --ms`：蜂鸣器测试。
- `request --func --param`：通用请求入口。

## 第二阶段：固件参数查看

在固件侧补齐请求数据返回：

- 车型：`FUNC_CAR_TYPE`。
- 电机 PID：`FUNC_SET_MOTOR_PID`。
- 偏航 PID：`FUNC_SET_YAW_PID`。
- 自动上报状态、电池状态、测试模式等运行时状态。

所有新增返回包必须先写协议文档和 `native_sim` 单元测试。

## 第三阶段：真实运动闭环

控制小车真实运动需要先完成硬件适配：

1. 电机 PWM 输出。
2. 编码器 QDEC 或 timer CNT 读取。
3. ADC 电池保护接入。
4. 10 ms 控制周期 smoke test。

在硬件适配完成前，上位机的运动命令只验证协议链路和服务分发，不代表电机已经动作。

## 验收标准

- Python 协议编解码有单元测试覆盖正常帧、错校验、半帧和主要返回包解码。
- CLI 在 `/dev/ttyUSB0` 上可关闭自动上报、请求版本、发送急停和运动命令。
- 固件新增协议能力必须通过 `native_sim` 测试和 `robotcar_stm32f103rc` 构建。

## 执行记录

### 2026-05-23

- 已实现 `tools/robotcar_host.py` CLI，支持监控、版本、状态、自动上报开关、运动、开环电机、急停、蜂鸣器和通用请求。
- 修复请求等待逻辑：`version`、`request` 会过滤无关自动上报帧，避免把 encoder/speed 误判为目标返回。
- 修复 `request --func` 与 argparse 命令处理函数字段冲突。
- 串口打开改为独占访问，并拉低 DTR/RTS，避免多个工具同时读写 `/dev/ttyUSB0`。
- 固件 USART1 改为纯协议通道：关闭 console/boot banner/printk，避免文本日志混入二进制协议。
- 固件 host UART RX 改为中断接收并通过消息队列交给主循环解析，避免 115200 bps 下轮询接收丢字节。
- 实测通过：`version` 返回 `V3.5`，`motion --vx 123 --vy -45 --vz 67` 后 speed 上报同步变化，`stop` 后速度归零，`auto-report off/on` 可关闭和恢复周期上报。
- 第二阶段参数查询已完成：固件支持请求车型、电机 PID、偏航 PID、CAN 蜂鸣、OLED 页和测试模式；上位机 `params` 命令可直接解码显示。
- 参数查询实测返回：`car_type value=1`，`motor_pid kp=0.800 ki=0.060 kd=0.500`，`yaw_pid kp=0.400 ki=0.000 kd=0.100`。
- 第三阶段电机 PWM 已启动：新增平台无关 `motor_pwm` 拆分测试，Zephyr 侧接入 TIM8/TIM1 八路 PWM；已烧录并通过 `motor --m1 0 --m2 0 --m3 0 --m4 0` 和 `stop` 安全 smoke test。
- 电机无动作排查：已恢复旧固件死区补偿，`motor-state` 可读取固件内 PWM 命令；M1/M2 最终输出方向按旧固件反向。
- 已烧录修复后的 Zephyr 固件并复测：`version` 返回 `V3.5`，空闲 `motor-state` 返回 `[0, 0, 0, 0]`，M1 `+5%` 短脉冲期间返回 `[1700, 0, 0, 0]`；已依次发送 M1-M4 `+5%` 和 M1 `+15%` 悬空短脉冲，发送后状态回到全 0。
- 原固件对比确认当前硬件车型为 Sunrise（`car_type=6`），M1 `+30%` 时 TIM8 `CCR2=0x09b0`。Zephyr 电机无动作根因是 `&timers8` 未声明 `STM32_SRC_TIMPCLK2`，导致 `pwm8` 设备初始化失败。
- 已修复 TIM8 timer clock source 并烧录复测：M1 `+30%` 时固件状态返回 `[2480, 0, 0, 0]`，TIM8 `CR1=0x81`、`CCER=0x1111`、`ARR=0x0e0f`、`CCR2=0x09af`、`BDTR=0x8000`，与原固件寄存器输出一致到 1 个计数内；随后依次发送 M1-M4 `+30%` 短脉冲并自动停止。
- 默认设置已改为 Sunrise，复位后无需再手动发送车型命令即可使用当前硬件匹配的死区补偿和 PID 默认值；重新烧录后直接查询 `car_type value=6`，M1 `+30%` 返回 `[2480, 0, 0, 0]`，停止后回到全 0。
- 车轮悬空条件下已人工确认 M1-M4 `+30%` 短脉冲均有转动，方向和通道符合预期；当前电机开环 PWM 验收通过。
- 已增加上位机 `encoder-state` 和 `speed-state` 查询命令；固件通过 TIM2/TIM4/TIM5/TIM3 QDEC 每 10 ms 更新编码器累计值和速度快照。
- `motion --vx --vy --vz` 已恢复为编码器反馈闭环：运动命令设置目标轮速，10 ms tick 用 PID 输出并补电机死区；`motor` 开环命令和 `stop` 会退出闭环并清零 PWM。
- 已烧录闭环版本并在车轮悬空条件下复测：`version` 返回 `V3.5`，空闲 `encoder-state`、`motor-state`、`speed-state` 均为 0；M1-M4 `+25%` 开环短脉冲均能触发对应编码器计数变化。
- 闭环 `motion --vx 100 --vy 0 --vz 0` 短测返回 `speed vx=137`，编码器四路同步增加；`motion --vx 0 --vy 100 --vz 0` 返回 `vy=68`；`motion --vx 0 --vy 0 --vz 1000` 返回 `vz=751`，编码器方向为 `[-, -, +, +]`。每次 `stop` 后 `motor-state` 回到 `[0, 0, 0, 0]`。
- 新增运动安全保护：非零 `motion` 命令 500 ms 内未刷新会自动停车；高 PWM 持续 300 ms 且对应编码器无有效变化时判定失速并停车。`motor` 开环、`stop` 和复位会解除闭环安全窗口。
- 新增 `motion-trace`：单次串口会话中按间隔重复发送 `motion`，并采集 `speed-state`、`motor-state`、`encoder-state` 合并成 CSV；命令结束或异常时自动发送 `stop`。
- 已烧录运动安全版本并复测：单次 `motion --vx 100 --vy 0 --vz 0` 后等待 0.75 s，`motor-state` 与 `speed-state` 均自动回到 0，编码器保留短运行累计值。
- 已验证 `motion-trace --vx 100 --vy 0 --vz 0 --duration 0.8 --interval 0.2` 能连续输出 CSV，结束后 `motor-state` 和 `speed-state` 自动归零。悬空采集中存在 PID 反向修正，下一阶段需围绕该 trace 数据调小超调和耦合。
- 已新增上位机 PID 设置命令：`pid motor --kp 1.0 --ki 0.02 --kd 0.1` 和 `pid yaw ...`，P/I/D 按协议乘 1000 后小端下发；默认不保存，只有显式 `--save` 才携带 `0x5F`。
- `motion-trace` 已支持 `--output`，便于保存每组 PID 调参 CSV 与后续对比。
- 已完成悬空调参：默认 Sunrise 电机 PID 从 `1.5/0.08/0.5` 调整为 `1.0/0.02/0.1`，并限制闭环 PID 反向输出，避免小反向修正被死区补偿放大为反向 PWM。
- 最终烧录复测：`params` 返回 `motor_pid kp=1.000 ki=0.020 kd=0.100`；`motion-trace --vx 100 --vy 0 --vz 0 --duration 1.2 --interval 0.2` 无负向 PWM，结束后 `motor-state` 为 `[0, 0, 0, 0]`。CSV 记录见 `docs/validation/`。
- 已新增 `reset-flash` 命令：发送 `FF FC 04 A0 5F 03` 删除 NVS 保存参数；实测发送后 `params` 仍返回默认 Sunrise PID。
- 已接入电池 ADC：PC4 / ADC1 IN14 通过 Zephyr ADC 读取 4 次平均，按旧固件 `raw * 3.30 / 4096 * 4.03` 换算为 `voltage_z10`，并在 10 ms tick 中更新 `speed-state`。
- 已烧录 ADC 版本并实测：`speed-state` 返回 `speed vx=0 vy=0 vz=0 voltage=8.0V`，`params` 返回 `car_type value=6` 和默认 PID `1.000/0.020/0.100`，`motor-state` 返回 `[0, 0, 0, 0]`。
- 已接入蜂鸣器 PC5 GPIO：`beep --ms 100`、`beep --ms 1`、`beep --ms 0` 均已通过上位机发送；发送后 `speed-state` 仍返回 `voltage=8.0V`。声音响动需现场确认。
- 已接入 KEY1 PD2 轮询：设备树改为 `GPIO_ACTIVE_LOW | GPIO_PULL_UP`，短按触发 50 ms 蜂鸣，长按 10 秒停车并响 1 s；烧录后 `speed-state` 和 `motor-state` 正常，按键动作待现场按键验证。
- 已新增 PWM 舵机命令：`pwm-servo --index 1 --angle 90` 使用旧协议 1 基通道 ID，`pwm-servo-all --j1 90 --j2 90 --j3 90 --j4 90` 同步设置四路角度；烧录后两条命令均可通过 `/dev/ttyUSB0` 发送，固件继续响应 `params`。
