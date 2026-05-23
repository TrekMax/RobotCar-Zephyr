# CAN1 接入计划

## 目标

恢复旧固件 CAN1 控制入口：标准帧 ID `0x000F`，DLC 固定 8，默认 `1 Mbps`，载荷格式为 `device_id, func, param[5], checksum`。CAN 收到有效控制帧后复用现有 `robotcar_command_service_handle_frame()`，保持串口和 CAN 命令语义一致。

## 方案

- 板级 DTS 启用 `&can1`，使用旧硬件引脚 PB8 RX、PB9 TX，即 `can_rx_remap1_pb8` 和 `can_tx_remap1_pb9`，并在 `chosen` 中设置 `zephyr,canbus = &can1`。
- `prj.conf` 启用 Zephyr CAN 和 STM32 bxCAN 驱动，bitrate 使用 devicetree `bitrate = <1000000>`，sample point 设置为约 77.8%，对齐旧固件 `BS1=6tq`、`BS2=2tq`。
- `main.c` 初始化 CAN 设备，添加标准帧过滤器，仅接收 `ROBOTCAR_CAN_STANDARD_ID`。
- CAN RX 回调只入队 `struct can_frame`，主循环中解析 `robotcar_protocol_parse_can()` 并分发命令，避免中断中执行业务逻辑。
- `FUNC_CAN_RX_BEEP` 打开后，收到任意 CAN 帧触发 50 ms 蜂鸣，兼容旧固件提示行为。

## 边界

- 本阶段只实现 CAN 控制帧接收；旧固件的 `CAN_Test_Send()` 和 CAN 返回包不是常规上位机协议路径，暂不实现。
- 如果总线无终端电阻或无第二节点，`can_start()` 仍可成功，但无法完成实物收发验证。

## 测试计划

- Python 源码测试覆盖 DTS CAN 引脚、Kconfig、主循环 CAN 初始化和入队处理。
- `python3 -m unittest discover -s tools/tests -v`。
- `west build -p always -b robotcar_stm32f103rc . -d build/robotcar`。
- 烧录后确认串口 `version`、`params` 仍正常；如现场有 CAN 节点，再发送 `FC 02 32 00 00 00 00 34` 验证蜂鸣器 50 ms 命令。

## 执行记录

### 2026-05-23

- 已启用 CAN1 bxCAN：PB8 RX、PB9 TX、标准帧 ID `0x000F`、1 Mbps、sample point 约 77.8%。
- 主循环通过 `can_add_rx_filter_msgq()` 接收 CAN 帧，解析后复用命令服务；CAN RX 蜂鸣开关打开时收到 CAN 帧触发 50 ms 蜂鸣。
- `python3 -m unittest discover -s tools/tests -v`：87 个测试通过。
- `west build -p always -b robotcar_stm32f103rc . -d build/robotcar`：Flash 72304 B / 250 KiB，RAM 9516 B / 48 KiB。
- `st-info --probe` 识别 ST-LINK V2J43S28 和 STM32F1xx_HD；`st-flash --connect-under-reset --reset --format=ihex write build/robotcar/zephyr/zephyr.hex` 烧录并校验通过。
- 串口回归通过：`version` 返回 `V3.5`，`params` 返回默认 Sunrise 参数，`beep --ms 50` 可发送。
- 当前主机无可见 SocketCAN 接口，CAN 总线实物收发待连接第二节点后验证。
