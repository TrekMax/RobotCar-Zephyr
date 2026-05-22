# 架构设计

## 分层原则

项目分为平台无关核心、服务层和 Zephyr 适配层。

- `app/core/`：协议编解码、PID、运动学、参数模型、SBUS 解析、灯效状态机。不得直接包含 Zephyr 头文件。
- `app/services/`：控制服务、自动上报、参数服务、安全保护、命令分发。通过接口调用硬件能力。
- `src/`：Zephyr 线程、消息队列、设备初始化、硬件驱动适配。
- `boards/robotcar_stm32f103rc/`：自定义板级 devicetree、pinctrl、Kconfig 和默认配置。
- `tests/`：`native_sim` 单元测试和可复用测试数据。

## 线程模型

| 线程 | 周期/触发 | 职责 | 优先级建议 |
| --- | --- | --- | --- |
| `control_thread` | 10 ms | 读取编码器快照、计算车体速度、运行 PID、输出电机 PWM | 最高 |
| `command_thread` | 事件驱动 | 处理 USART/CAN/SBUS 事件，执行命令 | 高 |
| `report_thread` | 1 ms tick / 40 ms 窗口 | 轮询发送速度、IMU、姿态、编码器等自动上报 | 中 |
| `safety_thread` | 10 ms | 电池保护、蜂鸣器超时、看门狗喂狗 | 中 |
| `imu_thread` | 10 ms | 读取和更新 IMU 数据 | 中低 |
| `ui_thread` | 10 ms / 低频刷新 | OLED、RGB、按键长按处理 | 低 |

ISR 只向 `k_msgq` 或 `ring_buf` 写入数据。CAN RX 不再直接调用命令执行函数，避免中断中运行复杂业务逻辑。

自动上报服务保持旧固件 40 ms 轮询窗口：计数为 1 时发送速度和电池，11 时发送 IMU 原始值，21 时发送姿态角，31 时发送编码器累计值；服务层只读取快照并调用发送接口，不直接访问传感器或 UART。

## 核心模块

- `protocol`：串口帧和 CAN 帧解析/打包，包含错误码、校验和、长度保护。
- `report_packet`：速度、编码器、IMU、版本等返回包负载打包，供自动上报和请求数据复用。
- `motion`：车型参数、速度解算、轮速目标生成。
- `pid`：位置式 PID，支持限幅、清零、参数更新。
- `settings`：Flash 参数默认值、范围校验、版本迁移。
- `sbus`：25 字节 SBUS 帧状态机和通道解码。
- `battery`：电池电压阈值、异常计数、低压/过压锁定状态，不直接读取 ADC。
- `rgb`：14 颗灯的颜色缓存、特效状态和电池电量显示公式，不直接驱动 SPI/PWM。
- `actuator_model`：电机、PWM 舵机、总线舵机命令模型。

## 硬件抽象接口

核心服务只依赖接口结构体，例如：

- `motor_if_set_pwm(id, pulse)`
- `encoder_if_snapshot(counts[4])`
- `packet_if_send_uart(data, len)`
- `packet_if_send_can(frame)`
- `storage_if_read/write(key, value)`

这样协议和运动控制可在 `native_sim` 使用 mock 测试，硬件适配层单独在 STM32F103RC 上验证。

## 性能策略

- 控制线程只做固定时间计算，不做 printf、Flash 写入、OLED 刷新或阻塞通信。
- 自动上报使用预分配缓冲区。
- RGB、OLED、总线舵机发送放入低优先级线程或工作队列。
- Flash 写入需要防抖和显式保存标志 `0x5F`，避免频繁擦写。
- 电池保护沿用旧固件连续 20 次异常后锁定的语义；普通车型低压阈值为 9.6 V、过压阈值为 13.0 V，Sunrise 为 6.5 V/8.5 V。
