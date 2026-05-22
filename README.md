# RobotCar Zephyr Firmware

本项目用于将现有 ROS-Driver-Board / Rosmaster STM32F103RC 固件重写为 Zephyr 应用。

当前阶段仅包含项目规范和设计文档。实现阶段将遵循 TDD：先提交测试，再提交满足测试的实现，每个功能新增、修改或修复单独提交。

## 目标

- 兼容现有串口和 CAN 通信协议。
- 保留小车运动控制、PID、编码器、电机 PWM、SBUS、总线舵机、PWM 舵机、RGB、OLED、电池保护和 IMU 功能。
- 使用 Zephyr 设备模型和 devicetree 管理硬件资源。
- 将平台无关逻辑拆分为可在 `native_sim` 上测试的模块。

## 文档

- `docs/requirements.md`：功能需求和验收标准。
- `docs/architecture.md`：模块设计和线程模型。
- `docs/hardware-map.md`：STM32F103RC 引脚与外设映射。
- `docs/protocol.md`：串口和 CAN 协议。
- `docs/test-plan.md`：TDD 测试计划。
- `docs/migration-plan.md`：迁移阶段和提交计划。
