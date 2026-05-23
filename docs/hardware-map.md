# 硬件资源映射

## MCU 与时钟

- MCU：STM32F103RCT6 / STM32F103RC，Cortex-M3。
- Flash：256 KiB。
- RAM：48 KiB。
- HSE：8 MHz，目标系统时钟 72 MHz。
- Zephyr 参考板：`stm32f103_mini`，实现时创建 `robotcar_stm32f103rc` 自定义板。

## 通信外设

| 功能 | 外设 | 引脚 | Zephyr 资源 |
| --- | --- | --- | --- |
| 上位机协议 | USART1 | PA9 TX, PA10 RX | `&usart1` |
| SBUS/蓝牙 | USART2 | PA2 TX, PA3 RX | 已接入 `sbus-uart` / `&usart2`，`100000 8E2` |
| 总线舵机 | USART3 remap | PC10 TX, PC11 RX | `&usart3` remap |
| CAN | CAN1 remap1 | PB9 TX, PB8 RX | 已接入 `&can1`，1 Mbps，标准帧 ID `0x000F` |
| ICM20948 SPI | SPI2 | PB13 SCK, PB14 MISO, PB15 MOSI, PB12 CS | 已接入 `imu-spi` / `&spi2` GPIO CS |
| OLED/MPU I2C | I2C2 或 GPIO bitbang | PB10 SCL, PB11 SDA | OLED 已接入 `&i2c2` / `zephyr,display` |
| RGB SPI | SPI3 | PB5 MOSI | 已接入 `rgb-strip`，WS2812 SPI 编码 |

## 电机 PWM

原固件使用 TIM8 和 TIM1 的 8 个比较通道输出双向 PWM。逻辑映射以寄存器写入为准，旧头文件中的 `M1A/M2A` 命名与实际 timer 通道存在交叉，迁移时必须用示波器或电机方向测试确认。

| 逻辑输出 | 原寄存器 | 预期引脚 |
| --- | --- | --- |
| M1 A | TIM8 CCR1 | PC6 |
| M1 B | TIM8 CCR2 | PC7 |
| M2 A | TIM8 CCR3 | PC8 |
| M2 B | TIM8 CCR4 | PC9 |
| M3 A | TIM1 CCR4 | PA11 |
| M3 B | TIM1 CCR1 | PA8 |
| M4 A | TIM1 CCR2N | PB0 |
| M4 B | TIM1 CCR3N | PB1 |

PWM 最大计数为 `3600`。非 Sunrise 车型死区补偿为 `1600`，Sunrise 为 `2000`。
为兼容旧固件 `Motor_Set_Pwm()`，M1/M2 在最终输出到 A/B 通道前会反向，M3/M4 保持原方向。
Zephyr STM32 PWM 驱动要求高级定时器同时声明 APB 门控时钟和 timer clock source；TIM8 必须在板级 DTS 中显式配置 `STM32_SRC_TIMPCLK2`，否则 `pwm8` 设备不会初始化，M1/M2 无实际输出。
当前实测板卡原固件车型为 Sunrise（`car_type=6`），Zephyr 默认设置与此保持一致；需要适配其他车型时通过上位机车型命令切换。

## 编码器

| 逻辑电机 | 原 timer | 引脚 | Zephyr 资源 |
| --- | --- | --- | --- |
| M1 | TIM2 remap1 | PA15, PB3 | `qdec` under `&timers2` |
| M2 | TIM4 | PB6, PB7 | `qdec` under `&timers4` |
| M3 | TIM5 | PA0, PA1 | `qdec` under `&timers5` |
| M4 | TIM3 | PA6, PA7 | `qdec` under `&timers3` |

编码器周期为 16 位，原固件每 10 ms 读取一次并将计数器重置到 `0x7fff`。Zephyr 固件已启用四路 `st,stm32-qdec`，并通过 `encoder-m1..encoder-m4` alias 绑定 TIM2/TIM4/TIM5/TIM3。TIM2 remap1 使用 PA15/PB3，板级 DTS 设置 `swj-cfg = "jtag-disable"`，保留 SWD 调试并释放 JTAG 引脚。当前 QDEC 配置为 `st,encoder-mode = <3>`、`st,input-filter-level = <FDIV16_N5>`、`st,counts-per-revolution = <1040>`，按 Sunrise 默认参数每 10 ms 采样。

## GPIO 与模拟量

| 功能 | 引脚 | 说明 |
| --- | --- | --- |
| 电池 ADC | PC4 / ADC1 IN14 | 已接入 `battery-adc`，4 次平均，旧固件比例换算 |
| 蜂鸣器 | PC5 | 已接入 `beeper`，高电平开启 |
| 状态 LED | PC13 | 原固件高电平开启 |
| 扩展 LED | PA12 | 系统使能状态 |
| KEY1 | PD2 | 已接入，上拉、低电平按下；短按蜂鸣，长按停车 |
| PWM 舵机 J1-J4 | PC3, PC2, PC1, PC0 | 已接入 Zephyr 软件 PWM，20 ms 周期、10 us tick；实物角度待验证 |

## 待确认点

- `host-uart`、`sbus-uart`、`servo-uart` devicetree alias 已建立；当前代码已用 USART1 中断接收上位机协议，USART2 接收 SBUS 帧并派发运动命令，USART3 发送总线舵机包。
- SBUS UART2 已通过构建、烧录和 USART1 回归；遥控接收机通道、failsafe 和实际运动方向仍需接收机实测。
- CAN1 已通过 Zephyr bxCAN 接入 PB8/PB9，并通过构建、烧录和串口回归；实际总线收发仍需连接第二 CAN 节点确认。
- 电机 PWM 已通过 TIM1/TIM8 devicetree 接入；非零占空比仍需在车轮悬空条件下确认 PWM 极性和电机方向。
- 编码器 QDEC 已启用到 devicetree；仍需通过 `encoder-state` 对比四路电机短脉冲，确认实际计数方向与旧固件一致。
- 电池 ADC 已通过 `speed-state` 验证可返回真实电压，2026-05-23 实测 `8.0V`；仍需用万用表确认比例误差。
- RGB 已使用 SPI3/PB5 接入 Zephyr WS2812 SPI 驱动；仍需目视或示波器确认颜色顺序、时序裕量和长时间稳定性。
- OLED 已使用 I2C2/PB10/PB11 接入 Zephyr SSD1306 + CFB，串口命令可切换并读回页面 flag；显示内容仍需人工目视确认。
- PWM 舵机 J1-J4 已使用 PC3/PC2/PC1/PC0 软件 PWM 接入，并通过上位机命令链路 smoke test；仍需实物舵机或示波器确认角度和抖动。
- TIM1 互补输出 `CH2N/CH3N` 已使用 `STM32_PWM_COMPLEMENTARY` 表达，仍需示波器或低占空比实测确认实际输出极性。
- ICM20948 已完成 SPI2 `WHO_AM_I`、复位、唤醒和 accel/gyro 原始寄存器读取；DMP 姿态融合和磁力计仍需单独接入并评估资源占用。
- MPU9250 当前使用 GPIO bitbang I2C，迁移时需与 OLED 共享或复用 Zephyr I2C2，并确认上拉和总线速度。
