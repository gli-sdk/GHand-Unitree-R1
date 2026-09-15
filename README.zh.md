# R1Ghand

[English](README.md) | **中文**

宇树 R1 上半身（12 电机）+ 双 GHand5 灵巧手的双臂遥操作项目，开箱即用提供两种场景：

- **仿真遥操** —— Isaac Lab 场景中完整加载 R1 上半身 + 双 GHand5，由 PICO 4 头显遥操作。
- **实机遥操** —— PICO 遥操经统一 GUI，通过宇树 DDS 驱动 R1 A5 真机上半身、通过 EtherCAT 驱动双 GHand5 灵巧手。

> **路径约定**：文档中 `~/R1Ghand` 均指本仓库。源码中不存在硬编码绝对路径，克隆到主目录后所有命令可直接复制运行。以 `~/...` 引用的外部 SDK 按 §4 安装，不随仓库分发。

## 1. 环境要求

| 要求 | 说明 |
|---|---|
| Ubuntu 22.04 | 已验证环境 |
| Python 3.11（conda 环境 `isaaclab_stable`） | 仿真 |
| Python 3.10（系统 Python，ROS2 Humble） | GUI 与遥操脚本 |
| Isaac Sim 5.1.0 + Isaac Lab 2.3.2 | 仅仿真需要 |
| ROS2 Humble（`/opt/ros/humble`） | 遥操脚本 |
| NVIDIA GPU | 仅仿真需要 |
| PICO 4 头显 + PICO PC 服务 | 遥操（仿真/实机均需要） |
| 宇树 R1 A5 | 仅实机场景需要 |
| 2× GHand5 + EtherCAT 网卡（默认 `eno1`） | 仅实机场景需要 |
| [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2) | 仅实机场景需要，见 §4.2 |
| [GHand-Python-SDK](https://gitee.com/glitech/GHand-Python-SDK) | 手部控制，见 §4.3 |

仅跑仿真不需要真机、unitree_sdk2 和手部 SDK；仅跑真机不需要 GPU 和 Isaac 环境。

## 2. 目录结构

```
R1Ghand/
├── config/                     # 参数解耦：YAML 配置 + 类型化加载器
│   ├── loader.py               # frozen dataclass 加载器，统一解析全部路径
│   ├── paths.yaml              # 包内资源、运行时文件、外部 SDK 路径
│   ├── hardware.yaml           # EtherCAT、GHand5 关节 id/限位、SHM 布局
│   ├── teleop.yaml             # Pico IP/端口/握力阈值、MANUS 遥操路径
│   ├── physics.yaml            # 仿真增益、摩擦、DIP 耦合、桌面、抓取参数
│   ├── ik.yaml                 # 两个 IK 求解器的参数
│   ├── assets.yaml             # 关节名表、场景摆放
│   ├── r1_poses.yaml           # 位姿数据（原样保留，由加载器加载）
│   └── r1ghand_hw.json         # GUI 运行时写入的网卡选择持久化
├── src/                        # 可复用模块，可独立 import/单元测试
│   ├── pico/
│   │   └── reader.py           # PICO ConsoleDemo 输出 → 状态 JSON（实机遥操）
│   └── retargeting/
│       ├── arm_ik.py           # 实机 IK（清洗后的 R1_A5_ArmIK，xr 缓存）
│       ├── head_frame.py       # 手柄位姿 play space → 头显参考系
│       ├── pico_mapping.py     # Pico → 双臂 IK 封装（头显系锚点 + 增量映射）
│       └── arm_ik_official.py  # CasADi+IPOPT IK，含肘部引导（仿真遥操）
├── scripts/
│   ├── GHand-R1-real/                # 实机案例
│   │   ├── control_r1ghand_gui_direct.py   # 实机遥操 GUI（Tkinter）
│   │   ├── hand_hardware.py          # pysoem EtherCAT 驱动，双 GHand5 共享 master
│   │   ├── glove_state_bridge.py     # 手套网关 ROS2 话题 → /tmp/r1_glove_state.json
│   │   ├── run_glove.sh              # 可选手套网关 + 桥启动脚本
│   │   ├── r1_arm_json_bridge.cpp    # C++ SHM ↔ DDS 桥（真机，随仓库提供源码）
│   │   ├── build_r1_bridges.sh       # 用 unitree_sdk2 编译 C++ 桥
│   │   ├── sdk_slave_index.patch     # GHand-Python-SDK 补丁（双手支持）
│   │   ├── r1_a5_ik_xr.py            # 随仓库提供的官方 R1_A5_ArmIK 原脚本；清洗版在 src/retargeting/arm_ik.py
│   │   ├── pico_dual_reader.py       # src/pico/reader.py 的原脚本（保留）
│   │   └── hand_eye_calib/           # 手眼标定工具集（眼在手外）
│   ├── GHand-R1-sim/                 # 仿真案例
│   │   ├── run_r1ghand.py            # Isaac Lab 仿真入口（--mode gui）
│   │   ├── pico_sim_teleop.py        # Pico 状态 → 仿真控制 JSON，支持录制回放
│   │   ├── r1_a5_ik.py               # Pinocchio 阻尼最小二乘 IK（pickle 缓存）
│   │   ├── r1_a5_ik_official.py      # 原脚本；逻辑已并入 src/retargeting/arm_ik_official.py
│   │   ├── build_r1ghand_urdf.py     # 重新生成 urdf/R1Ghand.urdf
│   │   ├── build_r1ghand_mjcf.py     # 重新生成 mjcf/R1Ghand.xml
│   │   ├── convert_to_usd.py         # URDF → USD 转换
│   │   ├── convert_recording_to_sim.py  # 实机录制 → 仿真回放 JSONL
│   │   └── diagnose_usd.py           # USD 资源诊断
│   └── run_pico_dual_bridge.sh       # 共用启动器：PICO PC 服务 + 读取器
├── meshes/                     # R1 与 GHand5 的 STL 网格
├── mjcf/                       # r1_upper.xml、R1Ghand.xml、手部 MJCF 源文件
├── urdf/                       # R1Ghand.urdf、ghand5_*.urdf、r1_a5.urdf + 网格
├── usd/v2/                     # R1Ghand.usda（仿真场景资源）
├── tmp/                        # 基于文件的 IPC 协议文件（运行时）
├── LICENSE                     # Apache-2.0
└── README.md / README.zh.md
```

`recordings/`、`external/` 与旧版 USD 转换产物本地存在但被 gitignore；重新生成方法见 §6 与 §9.6。

## 3. 硬件与关节命名

### 3.1 R1 上半身（12 电机）

| 电机 | 轴 | 范围（rad） | 峰值力矩（N·m） |
|---|---|---|---|
| waist_roll | X | [-0.524, 0.524] | 60 |
| waist_yaw | Z | [-2.618, 2.618] | 60 |
| left_shoulder_pitch | Y | [-3.142, 2.094] | 60 |
| left_shoulder_roll | X | [-0.227, 2.478] | 60 |
| left_shoulder_yaw | Z | [-1.920, 1.920] | 33 |
| left_elbow | Y | [-0.976, 2.185] | 33 |
| left_wrist_roll | X | [-1.920, 1.920] | 33 |
| right_shoulder_pitch | Y | [-3.142, 2.094] | 60 |
| right_shoulder_roll | X | [-2.478, 0.227] | 60 |
| right_shoulder_yaw | Z | [-1.920, 1.920] | 33 |
| right_elbow | Y | [-0.976, 2.185] | 33 |
| right_wrist_roll | X | [-1.920, 1.920] | 33 |

头部（pitch/yaw）同样纳入遥操通道，见下方 SHM 布局。

### 3.2 GHand5 灵巧手（单手 13 个主动关节）

两只 GHand5 共用同一个 EtherCAT master：左手从站索引 0，右手从站索引 1。单手 13 个主动关节：

| 关节 | GHand ID | 范围（deg） | 关节 | GHand ID | 范围（deg） |
|---|---|---|---|---|---|
| thumb_mcp | 1 | [0, 66] | middle_pip | 10 | [0, 90] |
| thumb_tmc_fe | 2 | [0, 50] | middle_mcp | 11 | [0, 90] |
| thumb_tmc_aa | 3 | [20, 90] | ring_pip | 13 | [0, 90] |
| thumb_tmc_ps | 4 | [-10, 60] | ring_mcp | 14 | [0, 90] |
| index_pip | 6 | [0, 80] | little_pip | 16 | [0, 74] |
| index_mcp | 7 | [0, 90] | little_mcp | 17 | [0, 90] |
| ff_mcp_aa | 8 | [-10, 10] | | | |

别名 `ff_/mf_/rf_/lf_` 分别对应食指/中指/无名指/小指，用于手套遥操。DIP 关节与 PIP 关节以 0.67 耦合。TPDO 大小 636/708 字节。全部 id 与限位均在 `config/hardware.yaml` 中。

### 3.3 共享内存布局（GUI ↔ C++ 桥）

实机 GUI 与 C++ DDS 桥通过 POSIX 共享内存交换 13 个关节值：

| 索引 | 关节 | 索引 | 关节 |
|---|---|---|---|
| 0 | left_shoulder_pitch | 7 | right_shoulder_yaw |
| 1 | left_shoulder_roll | 8 | right_elbow |
| 2 | left_shoulder_yaw | 9 | right_wrist_roll |
| 3 | left_elbow | 10 | head_pitch |
| 4 | left_wrist_roll | 11 | head_yaw |
| 5 | right_shoulder_pitch | 12 | waist_yaw |
| 6 | right_shoulder_roll | | |

该布局须与 `config/hardware.yaml`、`control_r1ghand_gui_direct.py`、`r1_arm_json_bridge.cpp` 三处保持同步；完整协议见 §7.2。

## 4. 安装

### 4.1 仿真环境

```bash
conda create -n isaaclab_stable python=3.11 -y
conda activate isaaclab_stable
pip install isaacsim==5.1.0 isaaclab==2.3.2
python -c "import isaacsim; import isaaclab; print('sim env OK')"
```

遥操 GUI 使用系统 Python（3.10 + ROS2 Humble）：

```bash
pip install pysoem pyyaml numpy
```

仅 IK 脚本需要（可选）：`pip install pinocchio casadi`。

### 4.2 unitree_sdk2 + C++ 桥（实机）

```bash
git clone https://github.com/unitreerobotics/unitree_sdk2.git ~/unitree_sdk2
cd ~/unitree_sdk2 && mkdir -p build && cd build && cmake .. && make
```

然后用本仓库脚本编译两个桥：

```bash
~/R1Ghand/scripts/GHand-R1-real/build_r1_bridges.sh          # 默认使用 ~/unitree_sdk2
```

脚本可传入 SDK 根目录参数。二进制输出到 `scripts/GHand-R1-real/`，已 gitignore。

### 4.3 GHand-Python-SDK + 双手补丁

```bash
git clone https://gitee.com/glitech/GHand-Python-SDK.git ~/GHand-Python-SDK
pip install pysoem
cd ~/GHand-Python-SDK && patch -p1 < ~/R1Ghand/scripts/GHand-R1-real/sdk_slave_index.patch
```

补丁为 SDK 的 `EthercatClient` 增加 `slave_index` 与 `shared_master` 参数，使两只手可共享同一总线（见 FAQ §9.3）。

### 4.4 PICO PC 服务（遥操）

PICO 4 头显遥操需要将 PICO 机器人服务安装于 `/opt/apps/roboticsservice`（提供 `ConsoleDemo`、`RoboticsServiceProcess` 与 SDK 库）。`scripts/run_pico_dual_bridge.sh` 负责启动与守护，支持环境变量配置：

| 变量 | 默认值 | 含义 |
|---|---|---|
| `PICO_ROOT` | `/opt/apps/roboticsservice` | 服务安装目录 |
| `PICO_PC_IP` | `192.168.1.184` | 本机 WiFi IPv4（必须与本地网卡匹配） |
| `PICO_SERVICE_PORT` | `63901` | 头显连接的 PC 服务端口 |

头显 IP `192.168.1.36` 在 `config/teleop.yaml` 中。

### 4.5 手套网关（可选）

数据手套遥操依赖 `ghand-io` 网关，该外部依赖体积大，**不随仓库分发**（`external/ghand-io`，已 gitignore）。如已获取网关，放入 `external/ghand-io` 后运行 `scripts/GHand-R1-real/run_glove.sh` 即可：脚本启动网关（端口 8080，可用 `GATEWAY_PORT` 覆盖）、选择 `ghand5` 映射并运行 `glove_state_bridge.py`，将手套 ROS2 话题转发到 `/tmp/r1_glove_state.json`。

### 4.6 随仓库提供的资源出处

以下文件复制自宇树官方开源仓库，随仓库提供以保证自包含：

- `urdf/r1_a5.urdf`（连同 `urdf/meshes/` 下其引用的 14 个网格）原样复制自 [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate)——宇树官方的 XR/VR 遥操作项目。**无需克隆 xr_teleoperate**：模型已随仓库内置。遥操 IK 模块通过 `config/paths.yaml` 中的 `ik_urdf` 加载它来计算 R1 A5 手臂运动学：`src/retargeting/arm_ik.py`（实机求解器）与 `src/retargeting/arm_ik_official.py`（仿真求解器，CasADi）；原脚本 `r1_a5_ik.py`（Pinocchio，缓存生成器）与 `r1_a5_ik_official.py`（CasADi）保留在 `scripts/GHand-R1-sim/`。仅当需要修改机器人模型或查阅原始工程时才需访问官方仓库。
- `scripts/GHand-R1-real/r1_a5_ik_xr.py` 改编自 [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate) 的 `teleop/robot_control/robot_arm_ik.py`——官方 `R1_A5_ArmIK` 双臂解算器（CasADi + IPOPT、URDF 关节限位、加权滑动平均滤波）。上游的 `pinocchio.casadi` 符号正运动学已替换为等价纯 CasADi 实现（与 Pinocchio 对比验证误差 1e-15），以适配 ROS Humble 的 Pinocchio 构建。该求解器的清洗版位于 `src/retargeting/arm_ik.py`（配 `pico_mapping.py` 封装），实机 GUI 的 PICO 遥操即使用它；原脚本保留在 `scripts/GHand-R1-real/`。
- `scripts/GHand-R1-real/r1_arm_json_bridge.cpp` 来自 [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2)（`example/r1/high_level`）——宇树官方实机运动控制 SDK（该 SDK 需要克隆并编译，见 §4.2）。

版权归原作者所有。

## 5. 快速开始

### 5.1 仿真遥操（Isaac Lab）

终端 1 —— 仿真：

```bash
conda activate isaaclab_stable
python ~/R1Ghand/scripts/GHand-R1-sim/run_r1ghand.py --mode gui
```

终端 2 —— PICO 桥（前置条件见 §4.4）：

```bash
cd ~/R1Ghand/scripts && ./run_pico_dual_bridge.sh
```

终端 3 —— 遥操数据注入仿真：

```bash
source /opt/ros/humble/setup.bash
python3 ~/R1Ghand/scripts/GHand-R1-sim/pico_sim_teleop.py
```

### 5.2 实机遥操（R1 A5 真机）

一次性准备：编译 C++ 桥（§4.2），并用以太网连接机器人。

终端 1 —— PICO 桥：

```bash
cd ~/R1Ghand/scripts && ./run_pico_dual_bridge.sh
```

终端 2 —— SHM ↔ DDS 桥（网卡名请替换为你机器上的，见 FAQ §9.2）：

```bash
cd ~/R1Ghand/scripts/GHand-R1-real
LD_LIBRARY_PATH=~/unitree_sdk2/thirdparty/lib/x86_64 ./r1_arm_json_bridge enx00e01b262837
```

终端 3 —— 遥操 GUI（双臂 + 双手）：

```bash
source /opt/ros/humble/setup.bash
python3 ~/R1Ghand/scripts/GHand-R1-real/control_r1ghand_gui_direct.py
```

GUI 通过 EtherCAT 网卡（默认 `eno1`）连接双手、通过共享内存连接双臂。在 GUI 中启用 PICO 输入后机器人即跟随头显。

## 6. 仿真详细说明

- `run_r1ghand.py --mode gui` 运行 240 Hz 物理循环（Isaac Sim 5.1.0 / Isaac Lab 2.3.2），全部关节采用位置 PID 驱动。刚度/阻尼、摩擦、DIP 耦合（0.67）、桌面与抓取参数均在 `config/physics.yaml`。
- 控制交互采用文件 IPC：`tmp/r1ghand_control.json`（输入）与 `tmp/r1ghand_state.json`（输出），原子写入（`.tmp` + `os.replace`）。`pico_sim_teleop.py` 读取 `/tmp/r1_pico_state.json` 并写控制文件，同时支持录制回放。
- IK：`src/retargeting/arm_ik.py` 为实机双臂求解器（随仓库提供的 `R1_A5_ArmIK` 清洗版，缓存至 `scripts/GHand-R1-real/r1_a5_ik_xr_cache.pkl`），GUI 的 PICO 遥操即使用它；`src/retargeting/arm_ik_official.py` 为仿真求解器（含肘部参考引导，CasADi + IPOPT，缓存至 `scripts/GHand-R1-sim/r1_a5_ik_cache.pkl` / `scripts/GHand-R1-sim/r1_a5_ik_casadi_cache.pkl*`），`pico_sim_teleop.py` 使用它；`r1_a5_ik.py` 为旧版 Pinocchio 阻尼最小二乘求解器，负责生成模型缓存。原脚本（`r1_a5_ik_official.py` 在 `scripts/GHand-R1-sim/`、`r1_a5_ik_xr.py` 在 `scripts/GHand-R1-real/`）保留作参考。各求解器均使用 `urdf/r1_a5.urdf`，自测需先 `source /opt/ros/humble/setup.bash`。
- 资源重新生成（脚本在 `scripts/GHand-R1-sim/`）：`build_r1ghand_urdf.py` 生成 `urdf/R1Ghand.urdf`（手部挂载变换为脚本顶部的常量：左手 xyz=(0,0,0) rpy=(0,1.5708,0)，右手 xyz=(0,0,0) rpy=(0,-1.5708,3.14159)）；`convert_to_usd.py` 将 URDF 转为 USD；`build_r1ghand_mjcf.py` 生成 `mjcf/R1Ghand.xml`；`diagnose_usd.py` 检查 USD 场景。随仓库发布的场景资源为 `usd/v2/R1Ghand.usda`。
- 录制：GUI「PICO 遥操作」页支持实机录制，写出 `recordings/real/pico_rec_*.jsonl`；`scripts/GHand-R1-sim/convert_recording_to_sim.py` 将单 JSON 格式的实机录制（`joint_names`/`frames`/`period`，如早期 `out.json`）转换为仿真回放文件存入 `recordings/sim/`。`recordings/` 已 gitignore。

## 7. 实机详细说明

### 7.1 架构

```
PICO 4 头显 ──WiFi──> RoboticsServiceProcess (:63901)
                              │ stdout
                              ▼
                     src/pico/reader.py ──> /tmp/r1_pico_state.json
                              │
                              ▼
           control_r1ghand_gui_direct.py（Tkinter GUI）
              │                           │
              │ /dev/shm                  │ pysoem EtherCAT
              ▼                           ▼
   /r1ghand_bridge_shm          GHand5 左手（从站 0）+ 右手（从站 1）
              │                           共享 master
              ▼
   r1_arm_json_bridge（C++，unitree_sdk2）
              │ DDS
              ▼
   rt/lowcmd @ 500 Hz ──> 宇树 R1 A5 上半身
```

### 7.2 共享内存协议

- 指令段：`/r1ghand_bridge_shm`，64 字节：`struct.pack('ii' + 'f'*13, active, write_counter, *13 floats)`。`active`：0 = 保持，1 = 运动，2 = 示教/零力（kp = kd = 0）。关节顺序见 §3.3。
- 状态段：`/r1ghand_bridge_state`，52 字节：13 个 float，顺序同上（来自机器人 lowstate）。
- GUI 写指令段，C++ 桥消费并发布 DDS；桥同时写状态段供 GUI 回显。

### 7.3 DDS 桥

`r1_arm_json_bridge` 以 500 Hz 发布 `rt/lowcmd`、订阅 `rt/lowstate`，启动时请求宇树 Release 运动控制服务——该服务调用是 lowcmd 生效的前提。由 `scripts/GHand-R1-real/build_r1_bridges.sh` 编译。

### 7.4 手部（EtherCAT）

`scripts/GHand-R1-real/hand_hardware.py` 实现双手驱动：单个 `pysoem.Master` 打开网卡（默认 `eno1`，可在 GUI 中选择并持久化到 `config/r1ghand_hw.json`），左手从站索引 0、右手从站索引 1。关节指令映射与硬件限位来自 `config/hardware.yaml`。

### 7.5 辅助桥

- `glove_state_bridge.py` —— 订阅手套网关 ROS2 话题（`/io_teleop/ghand5/joint_cmd_finger_left|right`），写 `/tmp/r1_glove_state.json` 供 GUI 使用。用 `scripts/GHand-R1-real/run_glove.sh` 启动（§4.5）。

## 8. 配置文件说明

| 文件 | 内容 |
|---|---|
| `config/paths.yaml` | 包内资源、运行时文件路径、外部 SDK 位置（`~/unitree_sdk2`、`~/GHand-Python-SDK`、MANUS 遥操二进制） |
| `config/hardware.yaml` | EtherCAT 网卡/从站偏移、GHand5 关节 id 与限位、TPDO 大小、SHM 名称/大小/布局 |
| `config/teleop.yaml` | Pico 本机/头显 IP、端口、握力阈值、超时；MANUS 遥操路径 |
| `config/physics.yaml` | 仿真增益、摩擦、DIP 耦合、平滑、求解器设置、桌面、抓取速度/容差 |
| `config/ik.yaml` | IK 增益、软限位、死区、臂长比例、腰关节偏航限位 |
| `config/assets.yaml` | 关节名表、手套镜像/别名映射、场景摆放 |
| `config/r1_poses.yaml` | 位姿数据（原样保留，由加载器提供） |
| `config/r1ghand_hw.json` | GUI 运行时写入的网卡选择持久化 |

运行时文件协议（非配置，供互通参考）：`tmp/r1ghand_control.json`、`tmp/r1ghand_state.json`、`tmp/r1ghand_object_ctrl.json`、`tmp/r1ghand_object_state.json`、`/tmp/r1_pico_state.json`、`/tmp/r1_glove_state.json`。

## 9. 常见问题（FAQ）

**9.1 如何不改代码修改 IP / 端口？**
遥操相关参数全部在 `config/teleop.yaml`；启动脚本还支持 `PICO_PC_IP` / `PICO_SERVICE_PORT` / `GATEWAY_PORT` 环境变量（§4.4）。C++ 桥的网络接口通过命令行参数传入。

**9.2 桥报网卡 `enx00e01b262837` 不存在？**
该网卡名与机器绑定。用 `ip link` 查看你的网卡，将连接机器人的网卡名作为参数传给 `r1_arm_json_bridge`。手部 EtherCAT 网卡同样可在 GUI 中选择。

**9.3 为什么要给 GHand SDK 打补丁？**
官方 `EthercatClient` 独占 `pysoem.Master` 且只支持从站 0。补丁增加 `slave_index` 与 `shared_master` 参数，使两只手共享同一网卡上的同一个 master，这正是本仓库所依赖的能力。

**9.4 为什么仓库里没有手套网关？**
`ghand-io` 是约 700 MB 的外部依赖，且手套遥操为可选功能。仓库因此 gitignore 了 `external/`，并在 §4.5 说明集成方式；其余场景均不依赖它。

**9.5 如何重新生成 USD/MJCF 资源？**
`scripts/GHand-R1-sim/build_r1ghand_urdf.py` → `scripts/GHand-R1-sim/convert_to_usd.py`（在 Isaac 环境中运行）→ `usd/v2/R1Ghand.usda`；`scripts/GHand-R1-sim/build_r1ghand_mjcf.py` → `mjcf/R1Ghand.xml`。旧版 USD 与录制数据按设计不入库。

**9.6 `scripts/GHand-R1-real/` / `scripts/GHand-R1-sim/` 里的 `.pkl` / `.casadi` 是什么？**
IK 缓存，首次求解时自动生成，已 gitignore，可随意删除，会自动重建。

## 10. 代码规范

1. **单一职责** —— 一个函数只做一件事，控制在 50 行以内；更长的函数拆分为辅助函数。
2. **嵌套** —— 嵌套不超过 3 层；更深的逻辑提取为函数。
3. **模块结构** —— 模块按业务域拆分，模块间通过函数调用交互。可复用逻辑放在 `src/`（每个模块可独立 import 与单元测试）；入口脚本位于 `scripts/GHand-R1-real/`（实机）与 `scripts/GHand-R1-sim/`（仿真），调用可复用逻辑。已迁移模块的原脚本保留在对应文件夹作参考，不再被引用。
4. **命名** —— 函数/变量用 snake_case，类用 PascalCase，常量用 UPPER_CASE；禁止无意义变量名。
5. **格式与注释** —— 4 空格缩进、行宽 ≤120、顶层函数之间空两行。注释只写为什么（动机、约束、坑），不写显而易见的代码做什么；docstring 用于概述模块/类用途。
6. **入口隔离** —— 每个脚本都有 `if __name__ == "__main__":` 入口守卫，保证模块可被测试导入。
7. **参数解耦** —— 源码中不出现硬编码绝对路径、IP 与魔法数字，全部集中在 `config/*.yaml`（shell 脚本使用 `${VAR:-default}` 环境变量模式；C++ 桥按设计保留协议常量内联——SHM 布局已在 §3.3/§7.2 文档化，须与 `config/hardware.yaml` 保持同步）。
8. **循环内异常捕获** —— 循环内的操作包裹 try/except，单帧/单次读数失败不中断整个循环。

**配置加载前置** —— 脚本统一使用标准前置代码加载配置：

```python
from pathlib import Path
import sys

PACKAGE_ROOT = Path(__file__).resolve().parents[2]   # 入口脚本位于 scripts/GHand-R1-*/
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config

CONFIG = load_config()
```

**Python 兼容** —— 类型注解、`from __future__ import annotations`，并保持双 Python 兼容（GUI 用 ROS2 Humble 的 3.10，仿真用 Isaac Lab conda 环境的 3.11）。
