# OLED 接入计划

## 目标

接入 128x32 SSD1306 OLED，使上电后能显示基础固件信息，并让上位机 `FUNC_OLED_FLAG` 切换电压、IMU、轮速和舵机测试页。首版优先保证驱动初始化、清屏、文本刷新和电压页可用。

## 旧固件行为

- OLED 控制器：SSD1306，I2C 地址 `0x3c`。
- 分辨率：128x32，I2C2 引脚 PB10 SCL、PB11 SDA。
- 初始化后显示车型和版本；`OLED_FLAG_NO_DISPLAY` 清屏。
- 页面定义：`0` 不显示，`1` IMU/YAW，`2` 电压，`3` 电机速度，`4` 串口舵机读数。
- 任务周期 10 ms；IMU 页约 50 ms 刷新，电压页约 1 s 刷新。

## 实现步骤

1. 在 DTS 的 `&i2c2` 下添加 `solomon,ssd1306` 节点，并设置 `zephyr,display`。
2. 启用 `CONFIG_DISPLAY`、`CONFIG_SSD1306`、`CONFIG_I2C`、`CONFIG_CHARACTER_FRAMEBUFFER` 和 1 KiB heap。
3. 新增平台无关 OLED 页面状态模块，覆盖 flag 校验、刷新节流、清屏请求和占位页面选择。
4. 新增 Zephyr OLED 适配层，使用 display/cfb API 初始化、清屏、绘制 4 行短文本并刷新。
5. 在 IO 初始化中显示启动页；`FUNC_OLED_FLAG` 更新页面；10 ms tick 按页面节奏刷新。
6. 烧录后用 `oled --flag 0/2/3` 做 smoke test，并确认串口协议和电机保持正常。

## 风险与边界

- OLED 需要人工目视验证；自动测试只覆盖 DTS、Kconfig、状态机和源码接入。
- IMU 和串口舵机读数页依赖后续传感器/舵机反馈，首版可显示占位或当前缓存值。
- I2C2 快速模式是否稳定需上板确认；若显示异常，先降到标准模式或对照旧固件 bitbang I2C。

## 当前验证记录

- 2026-05-23：`python3 -m unittest discover -s tools/tests -v` 通过 60 项。
- 2026-05-23：全部 20 个 `native_sim` 模块通过，包含 `oled` 状态机。
- 2026-05-23：`west build -b robotcar_stm32f103rc . -d build/robotcar` 通过，资源占用 Flash 61160 B、RAM 8172 B。
- 2026-05-23：使用 `st-info --probe` 识别 ST-LINK V2J43S28、F1xx_HD；`st-flash --reset --format=ihex write build/robotcar/zephyr/zephyr.hex` 烧录并校验通过。
- 2026-05-23：串口 `/dev/ttyUSB0` 验证 `speed-state` 为 `vx=0 vy=0 vz=0 voltage=8.0V`，`oled --flag 2/3/0/2` 均可由 `request --func 0x70` 读回，`motor-state` 保持 `[0, 0, 0, 0]`。
