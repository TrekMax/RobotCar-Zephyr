# 通信协议设计

本项目必须兼容现有固件通信协议。协议核心模块应为平台无关代码，并通过单元测试覆盖正常帧、半帧、错帧、校验失败、超长帧和连续帧。

## 串口帧格式

USART1 默认 `115200 8N1`。

| 字节 | 名称 | 说明 |
| --- | --- | --- |
| 0 | 帧头 | 固定 `0xFF` |
| 1 | 设备 ID | 主控下发为 `0xFC` |
| 2 | 长度 | 从长度字节到校验字节的字节数，即整包长度减 2 |
| 3 | 功能号 | 见功能号表 |
| 4..N-2 | 参数 | 多字节值使用小端序 |
| N-1 | 校验和 | 字节 2 到 N-2 累加后取低 8 位 |

底板返回包设备 ID 为 `0xFB`，即 `PTO_DEVICE_ID - 1`。

## CAN 帧格式

CAN1 默认 `1 Mbps`，标准帧 ID `0x000F`，DLC 固定为 8。

| 字节 | 名称 | 说明 |
| --- | --- | --- |
| 0 | 设备 ID | 固定 `0xFC` |
| 1 | 功能号 | 与串口功能号一致 |
| 2..6 | 参数 | 最多 5 字节 |
| 7 | 校验和 | 字节 1 到 6 累加后取低 8 位 |

CAN 压缩控制帧中的速度、角度多为有符号 8 位，固件内部按旧逻辑乘以 10。

## 功能号

| 功能号 | 名称 | 说明 |
| --- | --- | --- |
| `0x01` | `FUNC_AUTO_REPORT` | 设置或请求自动上报状态 |
| `0x02` | `FUNC_BEEP` | 蜂鸣器响铃时间，16 位小端 ms |
| `0x03` | `FUNC_PWM_SERVO` | 单个 PWM 舵机角度 |
| `0x04` | `FUNC_PWM_SERVO_ALL` | 四路 PWM 舵机角度 |
| `0x05` | `FUNC_RGB` | RGB 灯索引和 RGB 值 |
| `0x06` | `FUNC_RGB_EFFECT` | RGB 特效、速度、可选颜色 |
| `0x0A` | `FUNC_REPORT_SPEED` | 返回车体速度和电池电压 |
| `0x0B` | `FUNC_REPORT_MPU_RAW` | 返回 MPU9250 原始数据 |
| `0x0C` | `FUNC_REPORT_IMU_ATT` | 返回 IMU 姿态角 |
| `0x0D` | `FUNC_REPORT_ENCODER` | 返回四路编码器累计值 |
| `0x0E` | `FUNC_REPORT_ICM_RAW` | 返回 ICM20948 原始数据 |
| `0x0F` | `FUNC_RESET_STATE` | 停车、关灯、关闭蜂鸣器，需 `0x5F` |
| `0x10` | `FUNC_MOTOR` | 四路电机开环百分比 |
| `0x11` | `FUNC_CAR_RUN` | 运动状态、速度、偏航校正 |
| `0x12` | `FUNC_MOTION` | `Vx/Vy/Vz`，16 位小端 |
| `0x13` | `FUNC_SET_MOTOR_PID` | 电机 PID，P/I/D 为实际值乘 1000 |
| `0x14` | `FUNC_SET_YAW_PID` | 偏航 PID，P/I/D 为实际值乘 1000 |
| `0x15` | `FUNC_CAR_TYPE` | 车型设置/读取，保存需 `0x5F` |
| `0x20` | `FUNC_UART_SERVO` | 总线舵机读写位置 |
| `0x21` | `FUNC_UART_SERVO_ID` | 设置总线舵机 ID |
| `0x22` | `FUNC_UART_SERVO_TORQUE` | 总线舵机扭矩开关 |
| `0x23` | `FUNC_ARM_CTRL` | 六自由度机械臂同步控制/读取 |
| `0x24` | `FUNC_ARM_OFFSET` | 机械臂中位偏差保存/读取 |
| `0x30` | `FUNC_AKM_DEF_ANGLE` | 阿克曼默认舵机角度 |
| `0x31` | `FUNC_AKM_STEER_ANGLE` | 阿克曼转向角 |
| `0x50` | `FUNC_REQUEST_DATA` | 请求指定功能数据 |
| `0x51` | `FUNC_VERSION` | 固件版本 |
| `0x52` | `FUNC_NOW_YAW` | 当前偏航角 |
| `0x60` | `FUNC_CAN_RX_BEEP` | CAN 收包蜂鸣开关 |
| `0x70` | `FUNC_OLED_FLAG` | OLED 显示页选择 |
| `0xA0` | `FUNC_RESET_FLASH` | 重置 Flash 参数，需 `0x5F` |
| `0xA1` | `FUNC_TESE_MODE` | 测试模式开关，需 `0x5F` |
| `0xA2` | `FUNC_TEST_CLEAR_YAW` | 清除测试模式偏航角显示 |

## 返回结构

- 版本：`FF FB 05 51 major minor checksum`。
- 速度：`FF FB 0A 0A Vx_L Vx_H Vy_L Vy_H Vz_L Vz_H voltage checksum`，`Vx/Vy/Vz` 为 16 位小端有符号值。Zephyr 当前值由 10 ms 编码器偏移估算得到；`voltage` 为旧固件 `Bat_Voltage_Z10()` 的 8 位结果。
- 车型：`FF FB 05 15 car_type 00 checksum`，`car_type` 与 `robotcar_car_type` 枚举一致。
- 电机 PWM 状态：`FF FB 0B 10 M1 M2 M3 M4 checksum`，每路为当前输出到电机驱动前的 16 位小端有符号 PWM 计数。开环 `motor` 返回百分比换算后的 PWM，闭环 `motion` 返回 PID 加死区后的实际 PWM。
- 编码器：`FF FB 13 0D M1[4] M2[4] M3[4] M4[4] checksum`，每路 32 位小端有符号累计计数。
- MPU9250 原始值：`FF FB 15 0B gyro[3] accel[3] compass[3] checksum`，每项 16 位小端有符号值。
- ICM20948 原始值：`FF FB 15 0E gyro[3] accel[3] compass[3] checksum`，每项为 16 位小端有符号值。Zephyr 首版返回 ICM20948 accel/gyro 原始寄存器值，`compass[3]` 暂为 0。
- IMU 姿态角：`FF FB 09 0C roll pitch yaw checksum`，每项为弧度值乘 10000 后的 16 位小端有符号值。Zephyr 首版使用 accel/gyro 互补估算器；yaw 未使用磁力计校正，会随时间漂移。
- PID：`FF FB 09 func P_L P_H I_L I_H D_L D_H checksum`，`func` 为 `0x13` 或 `0x14`，P/I/D 按实际值乘 1000 后以 16 位小端返回。
- 阿克曼默认角：`FF FB 05 30 01 angle checksum`，`angle` 为当前默认舵机角度，范围 `0..180`。
- 单字节运行状态：`FF FB 04 func value checksum`，用于 `FUNC_CAN_RX_BEEP`、`FUNC_OLED_FLAG`、`FUNC_TESE_MODE` 等运行时开关或状态。

## 参数下发

- PID：`FF FC 0A func P_L P_H I_L I_H D_L D_H verify checksum`，`func` 为 `0x13` 或 `0x14`。P/I/D 为非负浮点值乘 1000 后的 16 位小端整数；`verify=0x5F` 时请求持久化，否则只修改运行时参数。
- 旧运动状态：`FF FC 07 11 flag state speed_L speed_H checksum`，`speed` 为 16 位小端无符号值，固件内部按旧规则乘以 10；`flag bit7` 表示偏航校正请求。`state`：`0` stop，`1` run，`2` back，`3` left，`4` right，`5` spin-left，`6` spin-right，`7` brake。
- 运动：`FF FC 0A 12 flag Vx_L Vx_H Vy_L Vy_H Vz_L Vz_H checksum`，`Vx/Vy/Vz` 为 16 位小端有符号目标速度，`flag bit7` 表示启用偏航修正。
- 开环电机：`FF FC 07 10 m1 m2 m3 m4 checksum`，每路为 `[-100, 100]` 的有符号百分比字节。
- 单路 PWM 舵机：`FF FC 05 03 id angle checksum`，`id` 为旧协议线上的 `1..4`，对应 J1..J4；固件内部映射为 `0..3`，`angle` 范围 `0..180`。
- 四路 PWM 舵机：`FF FC 07 04 j1 j2 j3 j4 checksum`，每个角度范围 `0..180`，对应 J1..J4。
- 阿克曼默认角：`FF FC 06 30 01 angle verify checksum`，`angle` 范围 `0..180`；`verify=0x5F` 时写入 NVS，否则只修改运行时默认角。
- 阿克曼转向角：`FF FC 05 31 id angle checksum`，`angle` 为有符号 8 位，范围 `[-45,45]`；`id=1` 只控制 J1 转向舵机，`id=0x81` 在 Ackerman 车型运动中同步更新后轮目标。
- OLED 页面：`FF FC 04 70 flag checksum`，`flag=0` 清屏，`1` IMU/YAW，`2` 电压，`3` 电机 PWM，`4` 串口舵机占位页。
- 清零偏航：`FF FC 04 A2 01 checksum`，重置 Zephyr 姿态估算器和姿态快照，不重置 IMU raw 数据。
- 重置 Flash 参数：`FF FC 04 A0 5F checksum`，删除 NVS 中保存的设置并恢复运行时默认值。
- 持久化范围：当前 Zephyr 固件将 `struct robotcar_settings` 写入尾部 NVS 分区，启动时先读取并 sanitize；读不到或校验失败时回退默认参数。

## 请求数据

主控通过 `FUNC_REQUEST_DATA` 请求状态：`FF FC 05 50 target_func param checksum`。当前必须支持：

| target_func | 返回功能号 | 返回内容 |
| --- | --- | --- |
| `0x51` | `FUNC_VERSION` | 固件主/次版本 |
| `0x01` | `FUNC_REPORT_SPEED` | 当前速度快照，兼容旧固件行为 |
| `0x10` | `FUNC_MOTOR` | 当前四路电机 PWM 命令 |
| `0x0D` | `FUNC_REPORT_ENCODER` | 编码器快照 |
| `0x0E` | `FUNC_REPORT_ICM_RAW` | ICM20948 原始数据，未识别 IMU 时不返回 |
| `0x0C` | `FUNC_REPORT_IMU_ATT` | IMU 姿态角，未识别 IMU 时不返回 |
| `0x13` | `FUNC_SET_MOTOR_PID` | 电机 PID |
| `0x14` | `FUNC_SET_YAW_PID` | 偏航 PID |
| `0x15` | `FUNC_CAR_TYPE` | 当前车型 |
| `0x30` | `FUNC_AKM_DEF_ANGLE` | 阿克曼默认舵机角度，payload 为 `01 angle` |
| `0x60` | `FUNC_CAN_RX_BEEP` | CAN 收包蜂鸣开关 |
| `0x70` | `FUNC_OLED_FLAG` | OLED 显示页 |
| `0xA1` | `FUNC_TESE_MODE` | 测试模式 |

自动上报线程应复用平台无关 `report_packet` 打包函数，再由 Zephyr 适配层选择 UART 或 CAN 发送；打包函数不得访问传感器、串口或全局硬件状态。

## 错误处理

- 帧头错误：丢弃当前字节并继续寻找 `0xFF`。
- 设备 ID 错误：丢弃当前帧。
- 长度超限：丢弃当前帧并记录统计计数。
- 校验失败：丢弃当前帧，不执行副作用命令。
- 保存类命令未携带 `SAVE_VERIFY=0x5F`：只修改运行时状态或直接拒绝，按旧行为逐命令确认。
