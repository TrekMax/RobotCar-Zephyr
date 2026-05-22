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

提交顺序：

1. 协议 parser/packer 测试。
2. 协议 parser/packer 实现。
3. PID 测试。
4. PID 实现。
5. 运动学测试。
6. 运动学实现。
7. SBUS 和总线舵机包测试。
8. SBUS 和总线舵机包实现。

阶段出口：`native_sim` 测试可覆盖核心协议和控制算法。

## 阶段 3：Zephyr 服务层

- 命令队列和事件模型。
- 参数服务和 settings/flash 后端。
- 自动上报服务。
- 安全服务：电池保护、看门狗、蜂鸣器超时。

阶段出口：在 `native_sim` 或 mock 设备下可跑通命令到服务状态变化。

## 阶段 4：硬件适配

提交顺序按风险从高到低：

1. UART1/2/3 收发适配。
2. CAN1 bxCAN 适配。
3. 电机 PWM 和编码器 QDEC。
4. ADC 电池、电蜂鸣器、LED、按键。
5. OLED I2C 和 RGB SPI。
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

- 阶段 0 正在执行。
- 尚未开始功能代码开发。
