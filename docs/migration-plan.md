# 迁移计划

## 阶段 0：文档与规范

- 初始化 git 仓库。
- 添加 `.agent` 规范、README 和构建命令文档。
- 输出需求、架构、硬件映射、协议、测试计划。
- 不引入业务代码。

## 阶段 1：Zephyr 工程骨架

- 创建 `robotcar_stm32f103rc` 自定义板，基于 `stm32f103_mini`。
- 添加最小 Zephyr app、`prj.conf`、CMake、空主线程。
- 验证 `west build -b robotcar_stm32f103rc .` 可生成固件。

## 阶段 2：平台无关核心

已完成：

- 协议 parser/packer：串口帧、CAN 帧、校验、长度保护。
- 自动上报打包：版本、速度、电池、编码器、IMU 原始值和姿态角返回包。
- PID：增量式、位置式、限幅、积分分离。
- 运动学：麦轮、四轮、阿克曼、编码器速度换算。
- SBUS：25 字节帧同步、通道解码、failsafe、车型运动映射。
- 总线舵机：移动、同步写、扭矩、ID、读角度包与响应解析。
- PWM 舵机：4 路角度状态、0-180 度范围、旧固件 10us tick 脉宽换算。
- 电池保护：车型阈值、异常计数、低压/过压锁定状态。
- RGB 状态机：14 颗灯颜色缓存、呼吸灯和电池电量显示核心。
- 配置模型：默认值、边界恢复、PID 千分位编码。

阶段出口：`native_sim` 测试可覆盖核心协议和控制算法。

## 阶段 3：Zephyr 服务层

已完成：

- 命令服务：解析协议帧并分发到 IO 回调，支持蜂鸣器、RGB/特效、复位状态、开环电机、旧 `CAR_RUN`、运动指令、PID、车型、总线舵机、请求数据、OLED/测试/Flash 维护命令。
- 控制服务：运动学目标、编码器速度换算、PID PWM 输出闭环。
- 自动上报服务：兼容旧固件 40 ms 上报窗口，支持速度、IMU、姿态、编码器快照发送。
- USART 适配框架：USART1 轮询解析上位机帧和发送自动上报包，USART3 发送总线舵机包。

待完成：

- 自动上报服务真实传感器快照接入；当前已接入编码器、ADC、ICM20948 raw 和轻量姿态估算，磁力计/DMP 仍未接入。
- 安全服务：电池保护、看门狗、蜂鸣器超时。

阶段出口：在 `native_sim` 或 mock 设备下可跑通命令到服务状态变化。

## 阶段 4：硬件适配

提交顺序按风险从高到低：

1. UART1/2/3 收发适配。
2. CAN1 bxCAN 适配。
3. 电机 PWM 和编码器 QDEC。
4. ADC 电池、电蜂鸣器、LED、按键。
5. RGB SPI 和 OLED I2C。
6. ICM20948/MPU9250。

阶段出口：各外设可独立 smoke test。

## 阶段 5：集成与兼容验证

- 上位机协议兼容测试。
- 旧固件行为对照测试：速度、编码器、PID、车型、自动上报。
- 性能测试：10 ms 控制周期抖动、自动上报负载、RGB/OLED 对控制线程影响。
- 资源测试：Flash/RAM 占用。

## 已知风险与处理

| 风险 | 优先级 | 处理方式 |
| --- | --- | --- |
| Zephyr 基础开销导致 Flash/RAM 紧张 | P0 | 禁用 shell，限制日志，拆分可选功能，持续记录 size |
| TIM1/TIM8 互补 PWM 映射复杂 | P0 | 先 devicetree 验证，不满足时封装 STM32 LL 适配 |
| 编码器重置语义与 Zephyr QDEC 不完全一致 | P1 | 优先 QDEC，必要时直接读写 timer CNT |
| RGB WS2812 时序依赖 SPI/DMA | P1 | 优先 SPI 编码，无法稳定则降级为可选功能 |
| ICM20948 DMP 代码量大 | P1 | 先保留第三方库隔离层，再逐步适配 |
| CAN 旧固件在 ISR 执行业务逻辑 | P2 | 新架构统一改为 ISR 入队、线程执行 |

## 当前状态

- 阶段 0、1、2 已完成。
- 阶段 3 已完成可测试服务骨架、自动上报调度、电池保护模型和 Zephyr NVS 参数持久化，安全服务硬件接入待补。
- 阶段 4 已完成 UART 基础适配、电机 PWM、编码器 QDEC、CAN、SBUS UART2、ADC、电池保护、蜂鸣器、LED、按键、PWM 舵机软件 PWM、RGB SPI 输出、OLED I2C 显示、ICM20948 SPI raw 和轻量姿态估算接入；磁力计/DMP 仍需后续实现。
- 当前 STM32F103RC 构建通过，最近一次资源占用：Flash 74844 B / 250 KiB，RAM 9780 B / 48 KiB；片内 Flash 尾部 6 KiB 保留为 NVS 参数区。
- 2026-05-23 已烧录 OLED 接入固件，串口验证 `speed-state`、`params`、`oled --flag 2/3/0/2`、`motor-state` 正常；OLED 画面本身仍需人工目视确认。
- 2026-05-23 已烧录 IMU 姿态估算固件，串口验证 `imu-state` 返回 ICM20948 accel/gyro 原始数据，`attitude-state` 返回非零 roll/pitch/yaw；yaw 无磁力计校正会漂移。
- 2026-05-23 已验证 `clear-yaw`，下发后 yaw 可清零并继续随 gyro 积分更新。
- 2026-05-23 已验证 NVS 参数持久化：`pid motor --kp 1.234 --ki 0.034 --kd 0.123 --save` 后复位仍可读回；发送 `FUNC_RESET_FLASH` 后复位恢复默认 PID。
- 2026-05-23 已接入 PWM 舵机软件 PWM：J1-J4 映射 PC3/PC2/PC1/PC0；烧录后 `version`、`pwm-servo --index 1 --angle 90`、`pwm-servo-all --j1 90 --j2 90 --j3 90 --j4 90`、`params` 均正常，实物角度和抖动仍需接舵机或示波器确认。
- 2026-05-23 已接入 CAN1 控制帧接收：PB8/PB9、1 Mbps、标准帧 ID `0x000F`，烧录后串口 `version`、`params`、`beep --ms 50` 回归正常；当前无 SocketCAN/第二节点，实际 CAN 收发待验证。
- 2026-05-23 已接入 SBUS UART2：PA2/PA3、`100000 8E2`，主循环解析 25 字节 SBUS 帧并复用运动命令服务；烧录后串口 `version`、`params`、`motor-state` 回归正常，遥控接收机实测待连接后完成。
- 2026-05-23 已接入阿克曼默认角和转向协议：`FUNC_AKM_DEF_ANGLE=0x30` 支持运行时/NVS 设置和读取，`FUNC_AKM_STEER_ANGLE=0x31` 控制 J1 转向舵机并在 Ackerman 运动中同步转向；烧录后串口 `params`、`ackerman-steer --angle 0`、`motor-state` 回归正常，Ackerman 实车机械方向和随车转向仍待对应底盘验证。
- 2026-05-23 已补齐旧 `FUNC_CAR_RUN=0x11` 控制入口：平台无关层按车型将状态/速度映射为 `motion` 命令，Zephyr IO 复用闭环控制和安全停车；烧录后 `car-run stop --speed 0` 回归为四路 0，低速 `car-run run --speed 20` 输出非零 PWM，随后 `stop` 回零。
- 2026-05-23 已实现 `motion`/`CAR_RUN` 的 yaw-adjust 闭环修正：下发瞬间锁定当前 yaw，控制服务每 10 ms 使用 yaw PID 调整左右轮目标；烧录后 `clear-yaw`、`attitude-state`、低速 `motion --yaw-adjust`、`motor-state`、`stop` 回归正常。当前 yaw 仍来自轻量估算器，未接磁力计，长期直行纠偏效果需继续路测。
