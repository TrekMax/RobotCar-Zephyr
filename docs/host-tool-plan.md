# 上位机调试工具需求与执行计划

## 背景

当前 USART1 同时输出 Zephyr 文本日志和旧固件兼容二进制协议包。`picocom` 可用于确认启动日志，但不能用于查看自动上报内容；上位机必须按 `FF FB len func payload checksum` 解析返回包。

## 第一阶段：CLI 调试工具

目标是在 `tools/robotcar_host.py` 提供可脚本化命令：

- `monitor`：持续解析并打印自动上报帧。
- `version`：请求固件版本。
- `status`：短时间内请求版本、速度和编码器。
- `auto-report on|off`：开关自动上报，可选保存。
- `motion --vx --vy --vz`：发送 `FUNC_MOTION` 控制命令。
- `motor --m1 --m2 --m3 --m4`：发送四路开环电机百分比。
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
