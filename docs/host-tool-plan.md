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
- `motor --m1 --m2 --m3 --m4`：发送四路开环电机百分比。
- `motor-state`：读取固件当前四路 PWM 命令，排查上位机命令链路。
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
- 剩余风险：物理转动仍需人工观察确认；若电机仍无动作，下一步应检查电机电源/驱动供电、TIM1/TIM8 PWM 引脚波形和原理图映射。
