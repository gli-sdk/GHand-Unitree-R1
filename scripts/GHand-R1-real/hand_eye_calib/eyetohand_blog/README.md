# eyetohand_blog —— 博客「眼在手外」子工程

来源: `/home/gl/1/眼在手外.py`（D435i + ROS2 的眼在手外标定，博主五步流程）。
本子文件夹是它的 R1 适配版子工程，两个文件:

| 文件 | 说明 |
|---|---|
| `眼在手外_原版.py` | 博客原代码逐字节拷贝（D435i 出厂内参 + ROS2 TF，参考用，不可在 R1 上直接跑） |
| `eyetohand_r1.py` | R1 适配版：一体化「采集→自动求解」单文件，复用本工程 `common.py` |

## 五步流程对照（博客 → R1）

| 步骤 | 博客（D435i + ROS2） | R1 A5 适配 | 原因 |
|---|---|---|---|
| ① 初始化相机 | SDK 读出厂内参 | 读 `calib/fisheye_K.npy`+`D.npy` + img 流(5001) | R1 全景是鱼眼且无出厂内参，必须先做内参标定 |
| ② 读取机器人 TF | `tf2_ros` 监听 base→gripper | 读 `/dev/shm` 关节反馈 + `fk_torso` 算 base2gripper | R1 无 ROS/TF，FK 已与官方 casadi 交叉验证(4.4e-16) |
| ③ 检测 ArUco | `estimatePoseSingleMarkers`（针孔） | `detectMarkers` + `fisheye_pnp`（undistortPoints→solvePnP） | 针孔 PnP 在鱼眼边缘会系统性失真 |
| ④ 采集多组数据 | S 键 + 重投影过滤(1.5px) + 平移/旋转去重 | 同（另加头/腰参考位门控 + `--auto` 自动挑选） | 相机在 R1 头部，头动则外参变、腰动则使用时要换算 |
| ⑤ OpenCV 标定 | 5 方法对比 + 综合评分选优 | 同 | 喂法一致，见下方「约定」 |

## 博客代码判定（重要）

- **五步流程本身正确**，可直接参考；采样技巧（重投影过滤、去重阈值、综合评分选优）
  已照搬到本子工程和主采集脚本。
- **博客的约定是对的**：`cv2.calibrateHandEye`（喂法 g2b, c2m）的返回值 X
  就是「camera坐标 → base坐标」的 cam2base，直接可用、**无需取逆**
  （内部模型 槽1_i·X·槽2_i = 常量，中间项正是 cam2base）。本工程早期版本
  曾误加 `inv(X)`（2026-09-01 修正），合成数据验证：中等旋转下 5 方法均
  恢复真值到机器精度（误差 ~1e-15）；大旋转(~π)下 PARK/ANDREFF 仍精确，
  TSAI/HORAUD/DANIILIDIS 数值稳定性下降——采集时注意相邻位姿的旋转步进
  不要太大。
- 博客的 ArUco 变量名 `R_target2cam` 有误导性：`estimatePoseSingleMarkers` 的
  rvec 实际是 **cam2marker**（物体系→相机系），内容喂对了、名字叫反了。
  本工程统一用 `cam2marker` 命名。

## 用法

```bash
# 前置: 已完成主流程①内参标定；关 GUI img 窗口；APP 预览页开启；
#       头部停在你想要的观察位、腰部摆好朝向（优先读 calib/head_ref.json，
#       否则自动锁定头+腰为参考位，R 重锁并保存）；采集期间腰部不动
python3 eyetohand_r1.py --side right --marker-len 0.08

# SPACE=记录（自动过滤重投影>4px、与已有位姿平移<2cm且旋转<3°的重复样本）
# 加 --auto 自动挑选（与主流程 capture_handeye_poses.py --auto 同款）:
#   夹爪停稳（--steady-window 窗内 ≥--steady-frames 帧相邻平移<--steady-tra 且
#   旋转<--steady-rot，窗口容错防单帧毛刺）→ 标记 0.05~0.8m
#   （--marker-d-min/--marker-d-max 可调）/重投影≤4px/参考位合格即自动记录；
#   同一位置重复自动剔除（与上一记录位姿 平移<5mm 且旋转<2° 跳过，
#   --min-shift-tra/--min-shift-rot 可调、设 0 关闭），
#   画面实时显示等待原因（未停稳/间隔中/未检出标记等），
#   终端同步打印 [auto] 等待: ...；采满 70 组自动求解
# 采满 70 组自动求解；Q 提前退出（≥8 组才求解）
```

输出: `calibration_data/calibration_<时间戳>.json`（博客式完整数据包，含 K/D、
采样记录、逐组残差）+ `calibration_data/imgs/<时间戳>/`（每组的帧快照，可回溯）
+ `calibration_data/cam2base.npy`/`.txt`（相机系→基座系，可直接用于主流程的
`T_base2obj = T_waist(q_w) @ cam2base @ T_cam2obj`）。

## 与主流程的关系

主流程（`capture_handeye_poses.py` + `calibrate_handeye.py`）是推荐的正式路径：
采集与求解分离，数据落在 `poses_handeye.jsonl`，便于回溯与复算。
本子工程是**一体化单文件版**，流程与博客一一对应，适合对照学习和快速验证；
两者求解约定完全相同，结果可互换。
