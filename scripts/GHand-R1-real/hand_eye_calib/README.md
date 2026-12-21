# R1 手眼标定（hand_eye_calib）

宇树 R1 头部全景相机（img 流 port=5001，1280x720@30Hz，146° 超广角）的手眼标定工具。
相机装在**头部**（2 自由度），不随夹爪运动 → 这是 **眼在手外（eye-to-hand）** 配置，
不是网上常见的眼在手内 AX=XB 教程那套。标定结果只在标定时的**参考位（头+腰）**有效
（无需回零：把头部摆到你想要的观察位、腰部摆到常用朝向，脚本自动锁定该位置为参考位）。

在 Ubuntu 22.04 上安装标定和相机接收依赖。标定结果仅适用于采集设备，请在本机重新生成。

```bash
sudo apt install libgl1 libglib2.0-0 gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-libav
python3 -m pip install --user -r ~/ghand_r1/requirements/calibration.txt
cd ~/ghand_r1/scripts/GHand-R1-real/hand_eye_calib
```

## 流程总览（两步，缺一不可）

```
① 鱼眼内参标定                    ② 手眼标定
capture_intrinsics.py   ──┐      capture_handeye_poses.py  ──┐
   (采集棋盘格图)          │         (采集 夹爪位姿+ArUco 位姿对)
     ↓                    │            ↓
calibrate_intrinsics.py ──┘      calibrate_handeye.py ────────┘
   → calib/fisheye_K.npy            → calib/cam2base.npy
     calib/fisheye_D.npy              (相机系 → 机器人基座系)
```

必须先做内参：R1 官方不提供出厂内参，全景相机是鱼眼（实测画面边缘桶形弯曲 ~115px、
四角暗角），针孔模型 + estimatePoseSingleMarkers 那条路在边缘会系统性失真。

## 通用前置条件（两个阶段都要）

1. **关掉 GUI 里的「img全景」视频窗口** —— 机器人用 UDP 单播推流，同一端口的两个
   接收者会互相抢流（内核随机投递）。GUI 本体继续开着，标定期间用它拖机械臂。
2. **保持手机 APP 预览页打开** —— 机器人只在此时推流，否则收不到帧。
3. 机器人开机、`../r1_arm_json_bridge` 运行中（脚本读 /dev/shm 的实时关节反馈）。

## ① 鱼眼内参标定

```bash
# 1) 打印棋盘格：9 列 x 6 行内角点，格子边长 3cm（= 10x7 格、27x18cm），贴硬板
# 2) 采集（手动 SPACE 保存；或加 --auto 自动挑选：板静止+构图变化+3x3 分区覆盖
#    自动拍，采满 30 张自动退出。覆盖中心/四角/边缘、远近、倾斜，建议 25+ 张）
python3 capture_intrinsics.py --board 9 6 --square 0.03 --auto

# 3) 标定（多尺度角点检测 → cv2.fisheye.calibrate，附针孔模型对照）
python3 calibrate_intrinsics.py --board 9 6 --square 0.03
```

判读：鱼眼 RMS < 1.0px 优秀；1.0~1.5px 可接受（720p 鱼眼的边缘角点残差天然偏大，
博客说的 <0.5px 偏乐观）。误差最大的图片建议删掉重采。

## ② 手眼标定

```bash
# 1) 打印 ArUco 标记（DICT_6X6_250, id=0），打印边长 8cm，贴硬板，再刚性固定
#    到夹爪/腕上（求解假设 gripper2marker 恒定，标记必须随夹爪一起动，不能手拿）
# 2) 把头部摆到你想用的观察位、腰部摆到常用朝向并保持（无需回零）。参考位
#    （头 pitch/yaw + 腰 yaw）存于 calib/head_ref.json：可在 GUI「R1手臂」页顶部点
#    「记住当前位为参考位」预先存好，脚本启动时自动读取；未存过则启动时自动锁定
#    当前头/腰位置；按 R 可重新锁定并保存。偏离参考位 >0.03rad 会红字警告并标红
#    记录；标定后头/腰跑偏，在 GUI 点「回参考位（头+腰）」即可一键复位
# 3) 采集：拖夹爪摆位姿（覆盖作业空间，平移跨度 >10cm、旋转跨度 >30°），
#    标记随夹爪一起动、朝向相机且离镜头 0.05~0.8m，SPACE 记录，建议 20+ 组；
#    或加 --auto（和内参 --auto 同款体验）：夹爪停稳（6 窗内 ≥3 帧相邻平移<8mm 且
#    旋转<3°，窗口容错防单帧毛刺，--steady-* 可调）+ 标记距离
#    0.05~0.8m（--marker-d-min/--marker-d-max 可调）/重投影≤4px（--max-reproj 调）
#    /参考位合格即自动记录；同一位置重复自动剔除（与上一记录位姿 平移<5mm 且
#    旋转<2° 跳过，--min-shift-tra/--min-shift-rot 可调、设 0 关闭），
#    采满 70 组自动退出；等待原因实时打印到终端（[auto] 等待: ...）
python3 capture_handeye_poses.py --side right --marker-len 0.08 [--auto]

# 4) 求解（多方法对比 PARK/TSAI/HORAUD/ANDREFF/DANIILIDIS，默认 PARK）
python3 calibrate_handeye.py --side right
```

## 输出文件

| 文件 | 含义 |
|---|---|
| `calib/fisheye_K.npy` / `fisheye_D.npy` | 鱼眼内参（Kannala-Brandt），图 1280x720 |
| `calib/intrinsics.txt` | 内参人可读版 + RMS |
| `calib/cam2base.npy` | 相机系 → 基座系（躯干系）4x4，头/腰=参考位 & waist=0 时有效 |
| `calib/cam2base.txt` | cam2base 人可读版（xyz 米 + rpy 度） |
| `calib/head_ref.json` | 标定参考位（头 pitch/yaw + 腰 yaw 弧度），GUI 按钮与采集脚本共用 |
| `poses_handeye.jsonl` / `poses_imgs/` | 采集的位姿对 + 图像快照（可回溯排查） |

## 使用标定结果

```python
import numpy as np
from common import load_K_D

K, D = load_K_D("calib")
T_cam2base = np.load("calib/cam2base.npy")

# 检测到目标位姿 T_cam2obj（相机系）后：
T_base2obj = T_cam2base @ T_cam2obj
# 若腰部转角 q_w 非零： T_base2obj = T_waist(q_w) @ T_cam2base @ T_cam2obj
# （T_waist = 绕 Z 轴旋转 waist_yaw；头+腰必须保持在标定时的参考位，否则相机外参已变）
```

## 注意事项

- **标定参考位（头部+腰部）**：相机装在头上，头部一动相机外参就变，腰动则
  使用结果时要额外换算。采集时把头部摆到你想用的观察位、腰部摆到常用朝向并
  保持，脚本自动锁定为参考位（按 R 重新锁定）；使用时同样要把头/腰放回该参考位。
  `capture_handeye_poses.py` 会记录 head_pitch/head_yaw/waist_yaw 及参考位，
  求解时自动排除偏离参考位的记录。GUI「R1手臂」页顶部有「记住当前位为参考位」和
  「回参考位（头+腰）」两个按钮，与采集脚本共用 calib/head_ref.json：前者把当前
  头/腰位置存为参考位，后者一键送回参考位（需勾选「同步真机 R1」）。
- **腰部**：腰部已纳入标定参考位（「回参考位（头+腰）」会连腰 yaw 一起复位）。
  正运动学按躯干系（不含 waist_yaw）计算，采集期间转腰不影响求解本身；
  但使用结果时需左乘 T_waist 换算，因此采集期间保持腰部不动、使用时用
  「回参考位」恢复采集姿态最省心。
- **夹爪 vs 标定板**：ArUco 标记必须刚性固定在夹爪/腕上、随夹爪一起动 ——
  求解模型假设 gripper2marker 恒定，标记与夹爪之间有任何相对运动都会让解失效
  （一致性检验会打印大误差，但脚本不会拦截，仍会保存 cam2base）。「手拿标记」
  只适用于阶段①内参标定的棋盘格（棋盘格不需要与机器人有任何固定关系）。
- **臂的基准点**：FK 输出 wrist_roll_link 沿局部 X 偏移 0.20m（ik.yaml 的
  ee_offset_x）后的末端系，与官方 IK 约定一致（已用官方 casadi FK 交叉验证）。
- 左右臂可分别标定（同一相机），`--side left|right`。
- 大幅移动相机模组（拆装）或改过头部装配后，需要重新标定。
