# Host Tool Commands

## 单元测试

```sh
python3 -m unittest discover -s tools/tests -v
```

## 串口调试

默认使用 `/dev/ttyUSB0`、`115200 8N1`：

```sh
python3 tools/robotcar_host.py monitor
python3 tools/robotcar_host.py version
python3 tools/robotcar_host.py status
python3 tools/robotcar_host.py auto-report off
python3 tools/robotcar_host.py motion --vx 100 --vy 0 --vz 0
python3 tools/robotcar_host.py stop
```

如果系统没有 `pyserial`，需要先安装 Python 串口依赖。
