# R1 A5 与双 GHand5 实机部署

[首页](../README.zh.md) · [硬件参考](hardware.zh.md) · [常见问题](troubleshooting.zh.md)

> **启动 DDS 桥前**，请按机器人厂商的操作规程完成开机与急停检查。桥启动时会请求释放运动控制服务并发送底层指令。清空运动范围，确认急停可用，确保没有其他程序同时控制机器人。

## 1. 准备主机

使用 Ubuntu 22.04 x86_64、ROS 2 Humble 和系统 Python 3.10。编译脚本使用 SDK 的 x86_64 库。实机运行无需 Isaac Lab。

```bash
sudo apt install build-essential cmake python3-tk python3-pip ros-humble-pinocchio
source /opt/ros/humble/setup.bash
python3 -m pip install --user numpy pyyaml pysoem casadi
python3 -c "import tkinter, pysoem, casadi, pinocchio, yaml"
git clone https://github.com/unitreerobotics/unitree_sdk2.git ~/unitree_sdk2
cmake -S ~/unitree_sdk2 -B ~/unitree_sdk2/build
cmake --build ~/unitree_sdk2/build
cd ~/ghand_r1
./scripts/GHand-R1-real/build_r1_bridges.sh ~/unitree_sdk2
```

确认输出包含 `[OK] r1_arm_json_bridge`。脚本在 C++ 源码目录生成一个可执行文件。

## 2. 配置灵巧手 SDK

获取与 V2.0.2 接口匹配的 [GHand Python SDK](https://github.com/gli-sdk/GHand-Python-SDK)，按 SDK 说明安装依赖。将 [paths.yaml](../config/paths.yaml) 中的 `sdk.adaptive_grasp_src` 指向 SDK 的 `src` 目录，默认为 `~/GHand-Python-SDK-V2.0.2/src`。进入实际 SDK 目录检查加载路径和客户端接口。

```bash
cd ~/GHand-Python-SDK-V2.0.2
PYTHONPATH="$PWD/src" python3 -c 'import inspect, ghand; from ghand.comm.ethercat_client import EthercatClient; print(ghand.__file__, inspect.signature(EthercatClient))'
```

如果 SDK 已支持 `slave_index` 和 `shared_master`，跳过补丁。对于缺少这些参数的旧版源码，在 SDK 根目录先检查[补丁](../scripts/GHand-R1-real/sdk_slave_index.patch)是否适用。检查失败时先核对 SDK 版本。

```bash
patch_file=~/ghand_r1/scripts/GHand-R1-real/sdk_slave_index.patch
git apply --check "$patch_file" && git apply "$patch_file"
```

## 3. 分终端启动

1. 启动 [PICO 桥](configuration.zh.md)，确认手柄数据持续更新。
2. 在第二个终端查看连接 R1 的网卡名称。完成安全检查后，按提示输入该名称。另留一张网卡给 EtherCAT。

```bash
cd ~/ghand_r1/scripts/GHand-R1-real
ip -br link
read -rp "R1 DDS interface: " R1_IFACE
test -n "$R1_IFACE" && ./r1_arm_json_bridge "$R1_IFACE"
```

3. 在第三个终端启动 GUI，确保运行用户有权访问 EtherCAT 网卡。

```bash
source /opt/ros/humble/setup.bash
cd ~/ghand_r1
python3 scripts/GHand-R1-real/control_r1ghand_gui_direct.py
```

检查 R1 反馈，选择 EtherCAT 网卡，核对左右手身份。确认 PICO 状态有效后再启用 **同步真机 R1** 和遥操。无需在 GUI 中重复启动 PICO 桥。若反馈停止更新或运动异常，按设备停机规程处理。

## 可选手套网关

使用 ROS 2 手套输入时，将另行获取的 `ghand-io` 网关放到 `external/ghand-io`，运行 [run_glove.sh](../scripts/GHand-R1-real/run_glove.sh)。[glove_state_bridge.py](../scripts/GHand-R1-real/glove_state_bridge.py) 将状态写入 `/tmp/r1_glove_state.json`。PICO 遥操无需此网关。
