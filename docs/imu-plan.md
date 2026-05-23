# IMU 接入计划

## 目标

恢复上位机可见的 IMU 数据链路。首版优先接入 ICM20948 的 SPI2 识别和 accel/gyro 原始数据读取，使 `FUNC_REPORT_ICM_RAW` 可返回真实变化数据；姿态融合、磁力计和 MPU9250 回退分阶段推进。

## 旧固件行为

- 默认优先 ICM20948，SPI2：PB13 SCK、PB14 MISO、PB15 MOSI、PB12 CS，模式 CPOL=1、CPHA=1。
- 若启用 MPU9250，则通过 I2C 扫描 `0x68`，失败后回退 ICM20948。
- ICM20948 `WHO_AM_I=0xEA`；初始化失败时旧固件会报警或进入空 IMU 模式。
- 自动上报窗口中 raw 数据使用 `FUNC_REPORT_ICM_RAW=0x0E`，姿态角使用 `FUNC_REPORT_IMU_ATT=0x0C`。

## 分阶段实现

1. 新增平台无关 IMU 转换模块，覆盖大端寄存器解码、传感器类型、无数据保护和快照填充。
2. 在 DTS 为 SPI2 添加 ICM20948 子节点和 `imu-spi` alias；PB12 使用 GPIO CS，SPI 模式由适配层配置。
3. 新增 Zephyr ICM20948 适配层：读 `WHO_AM_I`、复位、唤醒、读取 `ACCEL_XOUT_H..GYRO_ZOUT_L`。
4. 在 10 ms IO tick 中采样 IMU 并更新 `report_snapshot.imu_type/imu_raw`；姿态角暂保持 0，避免伪造融合结果。
5. 硬件验证后再接入 DMP/磁力计或轻量互补滤波，最后处理 MPU9250 I2C 回退。

## 风险与边界

- Zephyr 主线没有 ICM20948 现成驱动，本阶段使用板内 SPI 寄存器适配层，隔离在 `src/`。
- 首版 raw 包的 compass 三轴为 0，姿态角为 0；这能恢复上位机数据通路，但不等价于旧 DMP 融合结果。
- SPI2 与 PB12 CS 必须避免硬件 NSS/GPIO CS 冲突；测试会固定 DTS 资源。
- 后续引入 DMP 固件会显著增加 Flash/RAM，必须单独评估资源占用。

## 当前完成状态

- 已新增 `app/core/imu.c`，覆盖 ICM20948 12 字节 accel/gyro 大端寄存器解码和快照更新。
- 已在板级 DTS 接入 `imu-spi = &icm20948`，SPI2 使用 PB13/PB14/PB15 和 PB12 GPIO CS，模式由 `spi-cpol`/`spi-cpha` 描述。
- 已新增 `src/robotcar_icm20948.c`，启动时校验 `WHO_AM_I=0xEA`，10 ms tick 中读取 `ACCEL_XOUT_H..GYRO_ZOUT_L` 并更新 `FUNC_REPORT_ICM_RAW`。
- 已新增上位机 `imu-state` 与 `attitude-state` 命令；姿态角由轻量互补估算器输出，yaw 暂无磁力计校正。

## 实机验证

- 2026-05-23：`st-info --probe` 识别 F1xx_HD，`st-flash --reset --format=ihex write build/robotcar/zephyr/zephyr.hex` 烧录并校验通过。
- `/dev/ttyUSB0` 验证 `version`、`params`、`speed-state`、`motor-state` 正常；`imu-state` 返回 ICM20948 raw，例如 `gyro=[-64,-42,56] accel=[4988,10640,11064] compass=[0,0,0]`。
- `attitude-state` 返回非零姿态，例如 `roll=0.7573 pitch=-0.3135 yaw=0.0256`；yaw 会因 gyro 积分漂移。
