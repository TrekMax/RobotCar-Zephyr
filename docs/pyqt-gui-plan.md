# PyQt6 上位机方案

## 目标

首版 PyQt6 上位机用于 Zephyr 固件现场调试，提供串口连接、状态查看和低速运动控制。GUI 不定义新协议，只复用 `tools/robotcar_host.py` 中已经测试过的打包、解析和串口请求逻辑。

## 功能范围

- 串口连接：默认 `/dev/ttyUSB0`、`115200`，连接后独占串口。
- 状态查看：周期读取版本、速度、电机 PWM、编码器、姿态角和运行参数。
- 运动控制：支持 `motion Vx/Vy/Vz`、`CAR_RUN` 方向控制、`yaw-adjust` 开关和一键停车。
- 调试命令：支持清零 yaw、OLED 页面选择、蜂鸣器短响。
- 参数调整：支持电机 PID 和 yaw PID 运行时设置，确认稳定后可选择保存。

## 模块设计

- `tools/robotcar_gui_model.py`：平台无关 GUI 模型，负责输入校验、命令帧生成、状态格式化和轮询计划。
- `tools/robotcar_gui.py`：PyQt6 界面与串口工作线程，调用模型和 `robotcar_host` 协议层。
- `tools/tests/test_robotcar_gui_model.py`：覆盖 GUI 关键输入边界和命令映射，避免界面变更破坏协议。

## 安全约束

- 连接成功后默认先发送 `stop`，避免上次状态残留。
- 非零运动命令必须由按钮或显式发送触发，不在轮询线程中自动下发。
- GUI 停止按钮始终发送 `FUNC_RESET_STATE`，窗口关闭时再次尝试停车。
- 轮询超时只更新状态提示，不重复发送运动命令。

## 验证计划

1. 运行 `python3 -m unittest discover -s tools/tests -v`。
2. 无显示环境下执行 `python3 -m py_compile tools/robotcar_gui.py tools/robotcar_gui_model.py`。
3. 有桌面环境时运行 `python3 tools/robotcar_gui.py`，连接 `/dev/ttyUSB0` 后验证版本、参数、姿态、电机状态和停车命令。
