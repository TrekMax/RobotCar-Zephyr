# 设置持久化设计

## 目标

恢复旧固件参数保存能力：上位机发送带 `SAVE_VERIFY=0x5F` 的车型、自动上报、PID 等配置命令后，固件应写入片内 Flash；重新上电后从 Flash 加载；收到 `FUNC_RESET_FLASH` 后清除保存值并回到默认参数。

## 存储方案

- 使用 Zephyr NVS，避免直接操作 STM32F103RC Flash 页。
- 在片内 256 KiB Flash 尾部预留 `storage_partition`，应用镜像使用 `code_partition`，防止链接产物覆盖存储区。
- NVS 以 Flash 页大小作为 sector size，sector count 由分区大小除以页大小计算。
- 使用单一 NVS ID 保存完整 `struct robotcar_settings`。读取后调用 `robotcar_settings_sanitize()`，兼容版本变更和非法值。

## 启动与运行行为

1. `main()` 启动时先调用 `robotcar_zephyr_settings_load()`。
2. 加载失败或无记录时使用 `robotcar_settings_defaults()`，固件继续运行。
3. `robotcar_zephyr_io_init()` 和 `robotcar_command_service_init()` 使用同一份初始设置，确保控制服务、OLED 启动画面和上位机查询一致。
4. 命令服务处理带保存校验的参数命令后调用 `save_settings` 回调，Zephyr 侧写入 NVS。
5. `FUNC_RESET_FLASH` 先把运行时设置恢复默认，再由 Zephyr 侧删除 NVS 记录。

## 测试计划

- Python 源码结构测试：验证 DTS 分区、Kconfig、CMake、启动加载和 IO 回调接线。
- `west build -b robotcar_stm32f103rc`：验证 NVS/Flash 配置可在目标板构建。
- 实机验证：写入非默认 PID 并保存，复位后 `params` 仍返回新值；执行恢复默认后再次复位，确认回到默认值。

## 风险与优先级

| 风险 | 优先级 | 处理 |
| --- | --- | --- |
| 应用镜像覆盖存储区 | P0 | DTS 明确 `zephyr,code-partition` 和尾部分区，构建记录 Flash 占用 |
| Flash 写入影响 10 ms 控制周期 | P1 | 仅在显式 `0x5F` 保存命令中写入，不在周期任务中写入 |
| 旧版本或损坏数据导致异常配置 | P1 | 读取后统一 sanitize，读失败时降级默认参数 |
| 写入次数过多磨损 Flash | P2 | 上位机默认不保存，需用户显式加 `--save` |

## 验证记录

- 2026-05-23：`python3 -m unittest discover -s tools/tests -v` 通过 74 项工具测试。
- 2026-05-23：`west build -p always -b robotcar_stm32f103rc . -d build/robotcar` 通过，资源占用 Flash 67936 B / 250 KiB、RAM 8292 B / 48 KiB。
- 2026-05-23：`st-info --probe` 识别 ST-LINK V2J43S28、F1xx_HD；`st-flash --connect-under-reset --reset --format=ihex write build/robotcar/zephyr/zephyr.hex` 烧录并校验通过。
- 2026-05-23：串口保存 `motor_pid kp=1.234 ki=0.034 kd=0.123` 后软件复位仍读回该值；发送 `FUNC_RESET_FLASH` 后复位恢复默认 `motor_pid kp=1.000 ki=0.020 kd=0.100`。
