# 设置持久化验证记录

日期：2026-05-23
目标：STM32F103RC / RobotCar Zephyr 固件

## 构建与烧录

- `python3 -m unittest discover -s tools/tests -v`：74 项通过。
- `/home/trekmax/zephyrproject/.venv/bin/west build -p always -b robotcar_stm32f103rc . -d build/robotcar`：通过。
- 资源占用：Flash 67936 B / 250 KiB，RAM 8292 B / 48 KiB。
- `st-info --probe`：识别 ST-LINK V2J43S28，目标 F1xx_HD，Flash 262144 B，页大小 2048 B。
- `st-flash --connect-under-reset --reset --format=ihex write build/robotcar/zephyr/zephyr.hex`：写入并校验通过。

## 串口验证

初始参数：

```text
car_type value=6
motor_pid kp=1.000 ki=0.020 kd=0.100
yaw_pid kp=0.400 ki=0.000 kd=0.100
```

保存非默认参数：

```sh
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 pid motor --kp 1.234 --ki 0.034 --kd 0.123 --save
st-flash reset
python3 tools/robotcar_host.py --port /dev/ttyUSB0 --timeout 2 params
```

复位后读回：

```text
motor_pid kp=1.234 ki=0.034 kd=0.123
```

恢复默认：

```text
sent ff fc 04 a0 5f 03
motor_pid kp=1.000 ki=0.020 kd=0.100
```

## 结论

NVS 写入、启动加载和 `FUNC_RESET_FLASH` 删除记录均符合预期。尾部 6 KiB 存储分区未参与应用镜像链接。
