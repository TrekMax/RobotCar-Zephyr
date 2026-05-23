# Build Commands

## Zephyr 环境

从 Zephyr workspace 根目录或本项目目录均可构建。默认 workspace 位于 `/home/trekmax/zephyrproject`。
若 `west` 未在 `PATH` 中，使用 `/home/trekmax/zephyrproject/.venv/bin/west`。

## 单元测试

```sh
west build -b native_sim tests/<test-name> -d build/tests/<test-name>
west build -t run -d build/tests/<test-name>
```

用于运行平台无关模块测试，例如协议解析、PID、运动学和参数校验。

当前测试名：

```sh
battery beep bus_servo button command_service control_service encoder imu motion motion_safety motor_pwm oled pid protocol pwm_servo report_packet report_service rgb sbus settings status_led
```

## 固件构建

```sh
west build -b robotcar_stm32f103rc . -d build/robotcar
```

目标输出位于 `build/robotcar/zephyr/`，包含 `zephyr.elf`、`zephyr.hex` 和 `zephyr.bin`。

## 清理构建

```sh
rm -rf build/robotcar build/tests
```

仅删除本项目构建产物，不清理 Zephyr workspace。
