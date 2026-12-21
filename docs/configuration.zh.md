# PICO 与项目配置

[首页](../README.zh.md) · [仿真](simulation.zh.md) · [实机部署](real_robot.zh.md)

每次打开新终端后，请先进入仓库根目录。

## PICO 4

[下载 Ubuntu 22.04 amd64 安装包](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/tag/v1.0.0)。安装后确认 ConsoleDemo 有执行权限。

```bash
sudo apt install ./XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb
test -x /opt/apps/roboticsservice/ConsoleDemo || sudo chmod +x /opt/apps/roboticsservice/ConsoleDemo
```

[启动脚本](../scripts/run_pico_dual_bridge.sh)默认在 `/opt/apps/roboticsservice` 下查找 `ConsoleDemo`、`RoboticsServiceProcess` 和 `SDK/x64`。安装在其他目录时设置 `PICO_ROOT`。

将头显和电脑接入同一网络。按提示输入电脑的 Wi-Fi IPv4 地址，在头显的 PC 服务设置中填写相同地址。默认服务端口为 63901。

```bash
ip -4 -br address
read -rp "PC Wi-Fi IPv4: " PICO_PC_IP
export PICO_PC_IP
./scripts/run_pico_dual_bridge.sh
```

移动手柄，检查 `/tmp/r1_pico_state.json` 是否更新。启动脚本从环境变量读取 `PICO_PC_IP` 和 `PICO_SERVICE_PORT`。另在 [teleop.yaml](../config/teleop.yaml) 中更新 GUI 使用的电脑与头显地址。只启动一个 PICO 桥。

## 配置文件

| 文件 | 内容 |
|---|---|
| [paths.yaml](../config/paths.yaml) | 模型、SDK 源码、缓存和运行时文件 |
| [hardware.yaml](../config/hardware.yaml) | EtherCAT 网卡、从站偏移、关节限位与共享内存 |
| [teleop.yaml](../config/teleop.yaml) | 网络、握把阈值与超时 |
| [physics.yaml](../config/physics.yaml) | 仿真增益、摩擦、手指耦合与抓取参数 |
| [ik.yaml](../config/ik.yaml) | 逆运动学、死区和动作缩放 |
| [assets.yaml](../config/assets.yaml) | 关节名和场景布局 |
| [r1_poses.yaml](../config/r1_poses.yaml) | 预设姿态 |

GUI 将网卡选择保存到 `config/r1ghand_hw.json`。修改 YAML 后重启对应进程。

可选的 `ghand-io` 和 GHand Viewer 未随仓库分发。如需使用，请向 [项目团队](mailto:info@glitech.com) 咨询获取方式。Viewer 可执行文件和配套 URDF 在 `teleop.yaml` 的 `manus` 下设置，相对路径从仓库根目录解析。PICO 遥操无需这两项。
