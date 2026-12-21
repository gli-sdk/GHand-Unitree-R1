# GHand-R1

[English](README.md) | **简体中文**

GHand-R1 是面向宇树 R1 A5 上半身与双 GHand5 灵巧手的开源遥操作项目。你可以用 PICO 4 手柄控制双臂，在 Isaac Lab 中验证动作，也可以通过桌面控制界面操作实机和灵巧手。

[仿真指南](docs/simulation.zh.md) · [实机部署](docs/real_robot.zh.md) · [机器人模型](urdf/) · [常见问题](docs/troubleshooting.zh.md)

## 实机演示

| 汽车车灯总成转运 | 双灵巧手钢琴演奏 |
| :---: | :---: |
| [![机器人双手抬起车灯总成](demo/GHand5-Headlamp.jpg)](demo/GHand5-Headlamp.mp4) | [![机器人双手弹奏电子琴](demo/GHand5-Piano.jpg)](demo/GHand5-Piano.mp4) |
| [▶ 观看视频（0:27）](demo/GHand5-Headlamp.mp4) | [▶ 观看视频（1:24）](demo/GHand5-Piano.mp4) |

## 选择使用方式

| 使用场景 | 所需环境和设备 | 入口 |
|---|---|---|
| 查看或复用模型 | 对应格式的模型查看器 | [URDF](urdf/R1Ghand.urdf) · [MJCF](mjcf/R1Ghand.xml) · [USD](usd/v2/R1Ghand.usda) |
| 加载仿真场景 | NVIDIA GPU、Isaac Sim 5.1.0、Isaac Lab 2.3.2 | [启动仿真](docs/simulation.zh.md) |
| 仿真遥操、录制与回放 | 仿真环境、PICO 4 及 PC 服务、ROS 2 Humble | [配置遥操](docs/simulation.zh.md) |
| 实机遥操 | R1 A5、双 GHand5、DDS 与 EtherCAT 网卡、硬件 SDK、PICO 4 及 PC 服务 | [部署实机](docs/real_robot.zh.md) |

## 相关仓库

| 项目 | 用途 | 仓库 |
|---|---|---|
| GHand Python SDK | 连接灵巧手、发送控制指令并读取状态 | [GitHub](https://github.com/gli-sdk/GHand-Python-SDK) · [Gitee](https://gitee.com/glitech/GHand-Python-SDK) |
| GHand Assets | 获取 GHand 灵巧手的 URDF、MJCF、USD 模型及网格资源 | [GitHub](https://github.com/gli-sdk/GHand-Assets) · [Gitee](https://gitee.com/glitech/ghand-assets) |

## 快速开始

以下命令以 Ubuntu 22.04 为例，将仓库克隆到 `~/ghand_r1`。模型通过相对路径引用网格资源，请保留仓库目录结构。

在 GitHub 仓库首页选择 **Code → HTTPS**，复制仓库地址，运行以下命令并按提示粘贴地址。

```bash
read -rp "GitHub HTTPS URL: " REPO_URL
git clone "$REPO_URL" ~/ghand_r1
cd ~/ghand_r1
```

### 预览仿真场景

按[仿真指南](docs/simulation.zh.md)安装 Python 3.11 仿真环境后，在仓库根目录执行以下命令。预览场景无需头显或实机。

```bash
conda activate isaaclab_stable
mkdir -p tmp
python scripts/GHand-R1-sim/run_r1ghand.py --mode gui
```

窗口中应显示 R1 上半身和两只 GHand5。要用手柄控制双臂，请另开终端，使用系统 Python 3.10 完成[遥操配置](docs/simulation.zh.md)。

### 运行实机

按[实机部署指南](docs/real_robot.zh.md)编译宇树 DDS 桥、配置双手共用的 EtherCAT 主站并启动控制界面。实机运行无需 Isaac Lab。

> **安全提示**　启动 DDS 桥时，机器人运动控制权可能转交给本程序。请在启动桥之前确认急停可用，并清空机器人运动范围。

## 目录与文档

- [scripts/](scripts/) 提供[仿真](scripts/GHand-R1-sim/)与[实机](scripts/GHand-R1-real/)启动脚本。
- [src/](src/) 包含 PICO 输入、位姿映射与逆运动学模块，详见[控制架构](docs/architecture.zh.md)。
- [config/](config/) 集中管理[网络与仿真配置](docs/configuration.zh.md)、[关节限位与硬件映射](docs/hardware.zh.md)。

## 参与贡献

欢迎通过 GitHub Issues 提交问题和功能建议，也欢迎通过 Pull Request 贡献代码。

报告问题时，请附上运行环境、复现步骤及相关日志。

在安装了 Git、Bash、Python 3.10+ 和 PyYAML 的环境中，运行 `python3 scripts/check_offline.py` 检查脚本语法、配置、模型网格引用和文档链接。无需连接硬件。

## 联系我们

产品咨询与商务合作，请发送邮件至 [info@glitech.com](mailto:info@glitech.com)。

## 致谢与许可证

R1 A5 模型、网格及双臂逆运动学实现来自或改编自宇树的 [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate)。DDS 桥基于 [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2)，灵巧手控制使用 [GHand Python SDK](https://github.com/gli-sdk/GHand-Python-SDK)。

GHand-R1 采用 [Apache License 2.0](LICENSE)。第三方代码和资源遵循各自的许可证。 详见[第三方声明及待确认授权](THIRD_PARTY_NOTICES.md)。
