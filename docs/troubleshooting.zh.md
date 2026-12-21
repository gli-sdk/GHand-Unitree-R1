# 常见问题

[首页](../README.zh.md) · [仿真](simulation.zh.md) · [实机](real_robot.zh.md)

### 场景已加载，手臂没有跟随

按下握把键并移动手柄，依次检查以下文件。找到第一个停止更新的文件，检查对应进程。

| 文件 | 写入进程 |
|---|---|
| `/tmp/r1_pico_state.json` | `src/pico/reader.py` |
| `tmp/r1ghand_control.json` | `pico_sim_teleop.py` |
| `tmp/r1ghand_state.json` | `run_r1ghand.py` |

### PICO 提示 IP 无效或服务无法启动

用 `ip -4 -br address` 核对 `PICO_PC_IP`，此处应填写电脑地址。检查 `PICO_ROOT`，用 `ss -ltn` 确认监听端口。详见 [PICO 配置](configuration.zh.md)。

### Pinocchio model cache not found

按[仿真指南](simulation.zh.md)使用遥操程序所用的系统 Python 运行 `r1_a5_ik.py`，确认生成 `r1_a5_ik_cache.pkl`。只加载本机生成或来源可信的 pickle 文件。

### Python 找不到模块

在报错终端运行 `python3 -c "import sys; print(sys.executable)"`。Isaac Lab 使用 Python 3.11，遥操程序使用加载了 ROS 2 Humble 环境的 Python 3.10。若缺少 `ghand`，检查 `sdk.adaptive_grasp_src` 和 SDK 实际导入路径。

### GUI 没有 R1 反馈或只识别到一只手

保持运动控制关闭。R1 无反馈时检查 DDS 网卡及桥接日志。手部识别异常时检查 EtherCAT 网卡、接线、设备身份和 [SDK 兼容性](real_robot.zh.md)，并将检测到的输入长度与 [hardware.yaml](../config/hardware.yaml) 对照。
