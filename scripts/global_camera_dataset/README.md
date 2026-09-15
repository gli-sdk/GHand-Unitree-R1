# 全局相机数据集 (global_camera_dataset)

存放 R1 **全局相机**（头部全景相机）采集的数据集。相机 = `img` 流，UDP 端口 5001，
1280x720@30Hz，146° 超广角鱼眼镜头。数据集未来用于快递视觉模型（大小识别 / 单号面
检测），因此原始帧必须保留，内参随数据集归档（自描述）。

## 内参

- 内参已完成标定（鱼眼 Kannala-Brandt 模型），源目录:
  `../GHand-R1-real/hand_eye_calib/calib/`（`fisheye_K.npy` / `fisheye_D.npy` /
  `intrinsics.txt`，rms 0.4686 px，30 张标定图）。
- `calib/` 是本数据集的内参快照：`capture_dataset.py` 每次启动时从源目录同步
  （sha256 一致才跳过），因此每个会话的 `manifest.jsonl` 都记录了当时使用的内参
  sha256 —— 即使源目录之后变化，历史采集仍可复现。
- 采集时使用该内参对每帧做鱼眼矫正，成对保存：
  - `raw/`：原始鱼眼帧（**权威数据**，未做任何处理）
  - `undistorted/`：K/D 矫正帧（`cv2.fisheye.initUndistortRectifyMap`，
    `--balance` 可调）—— 仅为下游模型提供便利
- 注意：采集管线（`common.StreamReader`）自带 `videoflip method=clockwise`，
  标定 K/D 正是基于这种翻转后帧算出的 —— **不要**在数据集里再做任何旋转。

## 目录结构

```
global_camera_dataset/
├── capture_dataset.py   命令行采集脚本（SPACE 保存帧）
├── capture_gui.py       小界面采集（开始采集 → 实时画面 → 确认采集保存）
├── calib/               内参快照: fisheye_K.npy / fisheye_D.npy / intrinsics.txt
└── sessions/<时间戳>[_<场景名>]/   每次运行 = 一个采集会话
    ├── raw/0001.jpg …             原始鱼眼帧
    ├── undistorted/0001.jpg …     矫正帧（与 raw 同名成对）
    └── manifest.jsonl             首行以 # 开头 = 文件头（内参 sha256/来源/时间）；
                                    其后每行一条记录 {seq, ts, raw, undistorted}
```

## 采集前提（缺一不可）

1. **关掉 GUI 里的「img全景」视频窗口** —— UDP 单播同端口两个接收者互抢流。
   （GUI 本体可继续开着控制机械臂。）
2. **保持手机 APP 预览页打开** —— 机器人只在此时推流。
3. 纯采图不需要机械臂，桥（`r1_arm_json_bridge`）可选。

## 用法

### 小界面（推荐）

```bash
cd ~/R1Ghand/scripts/global_camera_dataset
python3 capture_gui.py [--session 传送带区域] [--balance 1.0] [--port 5001]
```

- `开始采集`：同步内参快照 → 建会话目录 → 后台线程取流，**实时画面**持续刷新
- `确认采集`：保存当前显示的这一帧（`raw` 原始帧 + `undistorted` K/D 矫正帧成对，
  JPEG 95），画面继续实时更新，可**反复点保存**
- `帧命名`：留空自动编号 `0001.jpg`；填了名字就按名字保存（重名自动加 `_2`/`_3`）
- `停止采集`：结束本会话；可再点 `开始采集` 开新会话
- 右侧面板显示会话目录、已保存数量、最近保存、K/D 参数与内参 sha256
- 顶栏指示灯：灰=空闲，黄=等待推流，绿=采集中，红=错误

### 命令行脚本

```bash
cd ~/R1Ghand/scripts/global_camera_dataset
python3 capture_dataset.py [--session 传送带区域] [--balance 1.0] [--interval 0]
```

- `SPACE` = 保存当前帧（raw + undistorted 成对）
- `Q` / `Esc` = 退出
- `--session 名称`：场景名拼在会话目录时间戳后（按场景分组，如 `传送带区域`、
  `放置区`）
- `--interval N`：每 N 秒自动保存（默认 0 = 纯手动）
- `--balance`：矫正视野取舍 —— `0` = 标准针孔裁剪（中央区域），`1.0` = 保留全视场
  （黑边，默认，不丢信息）

## 数据集自描述

每个会话目录 `manifest.jsonl` 首行（`#` 开头）记录了：会话名、创建时间、内参源路径、
三个内参文件的 sha256、图像尺寸、balance 值。内参文件本身在 `calib/` 里有一份快照，
两者合起来即可脱离源目录独立复现采集条件。
