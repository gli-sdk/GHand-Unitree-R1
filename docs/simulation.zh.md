# Isaac Lab 仿真

[首页](../README.zh.md) · [常见问题](troubleshooting.zh.md)

## 1. 加载场景

使用配备 NVIDIA GPU 的 Ubuntu 22.04 主机。创建仿真环境后，按 [Isaac Lab 安装指南](https://isaac-sim.github.io/IsaacLab/main/source/setup/installation/index.html) 选择项目使用的版本，安装 Isaac Sim 5.1.0 和 Isaac Lab 2.3.2。

```bash
conda create -n isaaclab_stable python=3.11 -y
conda activate isaaclab_stable
```

安装完成后，在同一环境中执行以下命令。

```bash
cd ~/ghand_r1
python -m pip install -r ~/ghand_r1/requirements/simulation.txt
python -c "from isaaclab.app import AppLauncher"
mkdir -p tmp
python scripts/GHand-R1-sim/run_r1ghand.py --mode gui
```

确认窗口显示 R1 上半身和双手，且 `tmp/r1ghand_state.json` 持续更新。若要遥操，保留此终端。场景直接加载仓库中的 [USD](../usd/v2/R1Ghand.usda)，这一步无需头显或硬件 SDK。

## 2. 准备手柄遥操

另开终端，使用 Conda 环境之外的系统 Python 3.10 和 ROS 2 Humble。为该解释器安装机器人运动学库 Pinocchio 的 Python 绑定。首次启动遥操前先生成模型缓存。

```bash
cd ~/ghand_r1
source /opt/ros/humble/setup.bash
sudo apt install python3-tk python3-pip ros-humble-pinocchio
python3 -m pip install --user -r requirements/teleop.txt
python3 -c "import tkinter, casadi, pinocchio as pin; print(pin.RobotWrapper)"
python3 scripts/GHand-R1-sim/r1_a5_ik.py
test -s scripts/GHand-R1-sim/r1_a5_ik_cache.pkl && echo "IK cache ready"
```

## 3. 连接 PICO 4

按 [PICO 配置说明](configuration.zh.md)在此终端启动桥接脚本。再打开第三个终端，使用系统 Python 启动控制界面。

```bash
source /opt/ros/humble/setup.bash
cd ~/ghand_r1
python3 scripts/GHand-R1-sim/pico_sim_teleop.py
```

确认 PICO 状态正常后，点击 **启用遥操**，按下单侧手柄握把键并小幅移动，观察仿真中同侧手臂是否跟随。点击 **停止遥操 (回原点)** 可停止跟随并回到初始姿态。

## 录制与模型转换

遥操界面支持录制和回放。[convert_recording_to_sim.py](../scripts/GHand-R1-sim/convert_recording_to_sim.py) 用于转换包含 `joint_names`、`frames` 和 `period` 的单个 JSON 对象。实机录制文件可能采用 JSONL，转换前先核对格式。

需要重建资源时，先用 [build_r1ghand_urdf.py](../scripts/GHand-R1-sim/build_r1ghand_urdf.py) 生成 URDF，再在 Isaac 环境运行 [convert_to_usd.py](../scripts/GHand-R1-sim/convert_to_usd.py)。用 [diagnose_usd.py](../scripts/GHand-R1-sim/diagnose_usd.py) 检查场景，用 [build_r1ghand_mjcf.py](../scripts/GHand-R1-sim/build_r1ghand_mjcf.py) 生成 MJCF。
