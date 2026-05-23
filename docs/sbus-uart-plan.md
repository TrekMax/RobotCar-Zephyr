# SBUS UART2 接入计划

## 目标

恢复旧固件 SBUS 遥控输入能力：USART2 使用 PA2 TX、PA3 RX，波特率 `100000`，偶校验，2 位停止位。收到合法 25 字节 SBUS 帧后，按旧固件车型映射生成运动控制命令，使遥控器可直接控制小车运动。

## 方案

- 板级 DTS 保持 `sbus-uart = &usart2`，并将 `&usart2` 配置为 `current-speed = <100000>`、`data-bits = <8>`、`parity = "even"`、`stop-bits = "2"`。旧 STM32 标准库的 `9b + even parity` 等价于 8 个数据位加 1 个校验位。
- `main.c` 初始化 `DT_ALIAS(sbus_uart)`，UART RX ISR 只读取字节并放入 `sbus_uart_rx_queue`，避免中断中执行解析和运动控制。
- 主循环调用 `robotcar_sbus_parse_byte()` 解析 25 字节帧，并调用 `robotcar_sbus_to_motion(command_service.settings.car_type, ...)` 复用现有车型映射。
- SBUS 运动结果封装为 `ROBOTCAR_FUNC_MOTION` 协议帧，再调用 `robotcar_command_service_handle_frame()`，保持 SBUS、上位机串口和 CAN 控制入口一致。
- SBUS `lost` 或 `failsafe` 帧由核心解析层将主要通道归中，最终派发零速度命令并触发现有停车路径。

## 边界

- 本阶段只接入 SBUS 遥控输入；旧固件 USART2 蓝牙 AT 初始化不是当前目标。
- 不处理 SBUS 信号反相硬件问题。旧板若依赖外部反相器，本固件保持同一 UART 配置。
- 没有 SBUS 接收机时只能完成构建、烧录和串口回归；实物遥控验证需要连接接收机并让车轮悬空。

## 测试计划

- Python 源码测试覆盖 USART2 `100000 8E2` DTS 配置、SBUS UART 中断入队、主循环解析和运动命令派发。
- `python3 -m unittest discover -s tools/tests -v`。
- `west build -p always -b robotcar_stm32f103rc . -d build/robotcar`。
- 烧录后用 USART1 验证 `version`、`params`、`motor-state` 正常；连接 SBUS 接收机后验证通道归中停车、推杆运动和 failsafe 停车。

## 执行记录

### 2026-05-23

- 已将 USART2 配置为 PA2 TX、PA3 RX、`100000 8E2`，并在主循环中接入 SBUS 字节队列、25 字节帧解析和车型运动映射。
- SBUS 帧转换后的运动命令封装为 `ROBOTCAR_FUNC_MOTION`，统一进入 `robotcar_command_service_handle_frame()`。
- `python3 -m unittest discover -s tools/tests -v`：89 个测试通过。
- `/home/trekmax/zephyrproject/.venv/bin/west build -b robotcar_stm32f103rc . -d build/robotcar`：Flash 73336 B / 250 KiB，RAM 9708 B / 48 KiB。
- `st-info --probe` 识别 ST-LINK V2J43S28 和 STM32F1xx_HD；`st-flash --connect-under-reset --reset --format=ihex write build/robotcar/zephyr/zephyr.hex` 烧录并校验通过。
- 串口回归通过：`version` 返回 `V3.5`，`params` 返回 Sunrise 参数，`motor-state` 返回 `[0, 0, 0, 0]`。
- 当前未接入 SBUS 接收机，遥控通道、failsafe 和实际运动方向仍需车轮悬空后实测。
