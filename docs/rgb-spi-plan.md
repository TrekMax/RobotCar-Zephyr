# RGB SPI 接入计划

## 目标

将现有平台无关 RGB 状态机连接到 Zephyr LED strip 驱动，使上位机 `FUNC_RGB` 和 `FUNC_RGB_EFFECT` 命令能实际驱动 14 颗 RGB 灯珠。

## 旧固件行为

- RGB 灯条数量：14 颗。
- 数据引脚：SPI3 MOSI，PB5。
- 颜色顺序：GRB。旧固件将颜色打包为 `green << 16 | red << 8 | blue`。
- SPI 编码：逻辑 `1` 为 `0xF8`，逻辑 `0` 为 `0x80`。
- SPI 时钟：SPI3 使用 APB1 分频 8，约 4.5 MHz。
- 上电初始化后清空灯条并立即刷新。

## 实现步骤

1. 在板级 DTS 启用 `&spi3`，添加 `worldsemi,ws2812-spi` 子节点和 `rgb-strip` alias。
2. 启用 `CONFIG_SPI`、`CONFIG_LED_STRIP` 和 `CONFIG_WS2812_STRIP_SPI`。
3. 新增 Zephyr RGB 适配层，将 `robotcar_rgb_state.pixel[]` 转换为 `struct led_rgb[]` 后调用 `led_strip_update_rgb()`。
4. 初始化时清空并刷新灯条；直接颜色命令立即刷新；灯效 tick 仅在状态变化时刷新，避免每 10 ms 阻塞 SPI。
5. 烧录后用上位机设置单色、全灭和呼吸灯做 smoke test。

## 风险与边界

- WS2812/SK6812 时序对 SPI 频率敏感，4.5 MHz 与旧固件一致，但仍需目视确认颜色和稳定性。
- Zephyr LED strip 更新是同步调用；当前 14 颗灯数据量小，预计在 10 ms 周期内可接受。
- 若 SPI3 单线 TX 在 Zephyr STM32 驱动上不可用，需要降级到手写 SPI 发送或定时器 PWM 方案。

## 验证记录

- 2026-05-23：已启用 SPI3/PB5 和 Zephyr `worldsemi,ws2812-spi` 驱动，固件构建通过；资源占用 Flash 38040 B、RAM 6784 B。
- 2026-05-23：烧录后 `speed-state` 返回 `voltage=8.0V`；上位机发送全绿、绿色呼吸和关闭命令成功；随后 `motor-state` 返回 `[0, 0, 0, 0]`。
- 2026-05-23：自动化和串口 smoke test 只验证命令链路、驱动绑定和固件存活；实际灯珠颜色、闪烁稳定性和时序裕量需现场目视或示波器确认。
