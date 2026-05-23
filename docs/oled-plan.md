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
2. 启用 `CONFIG_DISPLAY`、`CONFIG_SSD1306`、`CONFIG_I2C` 和 `CONFIG_CHARACTER_FRAMEBUFFER`。
3. 新增平台无关 OLED 页面状态模块，覆盖 flag 校验、刷新节流、清屏请求和占位页面选择。
4. 新增 Zephyr OLED 适配层，使用 display/cfb API 初始化、清屏、绘制 4 行短文本并刷新。
5. 在 IO 初始化中显示启动页；`FUNC_OLED_FLAG` 更新页面；10 ms tick 按页面节奏刷新。
6. 烧录后用 `oled --flag 0/2/3` 做 smoke test，并确认串口协议和电机保持正常。

## 风险与边界

- OLED 需要人工目视验证；自动测试只覆盖 DTS、Kconfig、状态机和源码接入。
- IMU 和串口舵机读数页依赖后续传感器/舵机反馈，首版可显示占位或当前缓存值。
- I2C2 快速模式是否稳定需上板确认；若显示异常，先降到标准模式或对照旧固件 bitbang I2C。
