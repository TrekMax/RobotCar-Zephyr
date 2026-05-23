# 电池 ADC 接入计划

## 目标

将 PC4 / ADC1 IN14 的电池电压采样接入 Zephyr 固件，自动上报中的 `voltage_z10` 返回真实电压，并复用现有电池保护模型在连续异常后停车。

## 旧固件行为

- ADC：`ADC1` 通道 14，PC4 模拟输入。
- 采样：每次取 4 次平均，ADC 分辨率 12 bit。
- 换算：`battery_v = raw * 3.30 / 4096 * 4.03`。
- 上报：`voltage_z10 = (int)(battery_v * 10)`。
- 保护：连续 20 次异常后锁定故障，Sunrise 低压/过压阈值为 `6.5V/8.5V`。

## 实现步骤

1. 在平台无关 `battery` 模块加入 ADC 原始值到 `voltage_z10` 的换算函数，并用 `native_sim` 覆盖边界值。
2. 在板级 DTS 增加 `battery_adc` 节点，绑定 `ADC1 channel 14`，启用 `CONFIG_ADC`。
3. 新增 Zephyr ADC 适配层，初始化通道、读取 4 次平均并调用平台无关换算。
4. 在 `robotcar_zephyr_io_tick_10ms()` 中更新 `report_snapshot.speed.voltage_z10`，调用 `robotcar_battery_update()`；若电池故障锁定，则停车。
5. 烧录后通过 `speed-state` 验证电压字段不再为 `0.0V`，并记录结果。

## 验证记录

- 2026-05-23：已接入 `battery-adc` devicetree 节点，使用 PC4 / ADC1 IN14，采样时间设置为 240 tick，读取 4 次平均后按旧固件公式换算。
- 2026-05-23：`robotcar_stm32f103rc` 构建通过，输出 `zephyr.hex` / `zephyr.bin`；烧录后 `speed-state` 返回 `voltage=8.0V`。
- 2026-05-23：`params` 返回 `car_type value=6`、`motor_pid kp=1.000 ki=0.020 kd=0.100`，`motor-state` 返回 `[0, 0, 0, 0]`，电池保护未误触发停车。

## 风险与边界

- 未接电池或分压异常时可能读到低压并触发停车；首版只在 ADC 初始化成功后启用保护。
- 当前已验证串口上报链路，未用万用表做绝对精度校准；后续需要记录万用表读数与 `speed-state` 的误差。
- 电池故障锁定保持到复位，符合旧固件行为。
