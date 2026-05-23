# IMU 姿态估算计划

## 目标

在 ICM20948 raw 数据链路已验证的基础上，恢复 `FUNC_REPORT_IMU_ATT=0x0C` 的可用姿态输出。首版使用轻量互补估算器，输出 roll、pitch、yaw 的弧度值乘 10000，保持协议兼容；DMP、磁力计和 MPU9250 回退后续单独评估。

## 算法边界

- ICM20948 默认量程：accel `+-2g`，gyro `+-250 dps`，按寄存器原始值换算。
- roll/pitch 使用加速度计估算静态姿态：`roll=atan2(ay,az)`，`pitch=atan2(-ax,sqrt(ay^2+az^2))`。
- gyro 用于 10 ms tick 内的短时积分；roll/pitch 采用互补滤波回拉到加速度计姿态，yaw 暂按 gyro Z 积分。
- yaw 没有磁力计校正，会随时间漂移；因此只作为首版运动状态参考，不等价于旧 DMP 绝对航向。
- 输出限制在 `[-pi, pi]`，防止长期积分溢出协议字段。

## 实现步骤

1. 扩展 `app/core/imu.c`，新增平台无关姿态估算状态、初始化和更新函数。
2. 在 `tests/imu` 中覆盖水平姿态、roll/pitch 计算、yaw gyro 积分、空参数和时间步边界。
3. 在 Zephyr IO 状态中持有姿态估算器，ICM20948 raw 采样成功后同步更新 `report_snapshot.attitude`。
4. `FUNC_TEST_CLEAR_YAW` / 上位机 `clear-yaw` 重置姿态估算器和姿态快照，不重置 IMU 设备，也不影响 raw 数据。
5. 更新协议和迁移文档，明确首版 yaw 漂移风险。
6. 构建、烧录并使用 `attitude-state` 做实机 smoke；倾斜车体时 roll/pitch 应有明显变化。

## 风险

- 轴向符号可能与旧 DMP 输出存在差异，需要实机倾斜对比后再定型。
- 无磁力计校正时 yaw 长时间漂移不可避免，后续接入 AK09916 或 DMP 后再提升。
- 使用 `atan2f/sqrtf` 会增加少量 Flash 占用，需要持续记录资源变化。

## 当前状态

- 已实现平台无关 `robotcar_imu_attitude_estimator`，`tests/imu` 覆盖水平姿态、roll/pitch、yaw 积分和边界参数。
- 已在 Zephyr 10 ms IO tick 中接入姿态更新，`FUNC_REPORT_IMU_ATT` 返回估算后的 roll/pitch/yaw。
- 2026-05-23 STM32F103RC 构建通过，资源占用 Flash 63284 B / 256 KiB，RAM 8204 B / 48 KiB。
- 2026-05-23 烧录后 `/dev/ttyUSB0` 验证 `attitude-state` 返回 `roll=0.7573 pitch=-0.3135 yaw=0.0256`，连续读取 yaw 按 gyro 积分缓慢变化。
- 2026-05-23 已接入 `clear-yaw` 上位机命令，实测 yaw 从 `0.0271` 清到 `0.0001` 后继续积分更新；构建资源占用 Flash 63308 B / 256 KiB，RAM 8204 B / 48 KiB。
