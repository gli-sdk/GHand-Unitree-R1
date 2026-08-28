#!/usr/bin/env python3
"""R1 手眼标定公共工具。

- StreamReader  : 用 gst-launch 接收 R1 头部相机的 RTP/H264 流（默认 5001 全景），
                  输出经 videoflip clockwise 旋转后的 1280x720 BGR 最新帧。
- read_arm_state: 从 /dev/shm/r1ghand_bridge_state 读取真机 13 关节实时反馈
                  （由 ./bin/r1_arm_json_bridge 每周期写入，DDS "rt/lowstate" 的 motor q）。
- fk_torso      : 按 urdf/r1_a5.urdf 解析的机械臂正运动学（肩→肘→腕 + ee_offset_x=0.20），
                  基座为躯干系（waist_yaw=0 时的 pelvis 系），不含头部关节。
- fisheye_pnp   : 鱼眼相机下的 ArUco 位姿估计（undistortPoints + solvePnP，绕开仅支持
                  针孔模型的 estimatePoseSingleMarkers）。
- 变换工具      : SE3 求逆、位姿互查、xyz+rpy(度) 存取。
"""
from __future__ import annotations

import mmap
import os
import select
import signal
import struct
import subprocess
import time
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
URDF_FILE = PACKAGE_ROOT / "urdf" / "r1_a5.urdf"

# config/ik.yaml: wrist_roll_link 沿局部 X 到手掌参考点（末端）的偏移
EE_OFFSET_X = 0.20

# config/hardware.yaml shm 段：52 字节 = 13 个 float32，顺序如下
SHM_STATE_FILE = "/dev/shm/r1ghand_bridge_state"
SHM_STATE_SIZE = 52
SHM_JOINT_NAMES = [
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint",
    "head_pitch_joint", "head_yaw_joint", "waist_yaw_joint",
]

# urdf/r1_a5.urdf 中各臂的关节链（与官方 IK r1_a5_ik_official.py 的
# chains [2..6]/[7..11] 一致，不含 waist_yaw/head）
ARM_CHAINS = {
    "left": ["left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
             "left_elbow_joint", "left_wrist_roll_joint"],
    "right": ["right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
              "right_elbow_joint", "right_wrist_roll_joint"],
}

# 全景流经 videoflip clockwise 旋转后为 1280x720（官方规格 RGB 1280x720 @30Hz）
FRAME_W, FRAME_H = 1280, 720
FRAME_BYTES = FRAME_W * FRAME_H * 3


# --------------------------------------------------------------------------- #
# 视频流
# --------------------------------------------------------------------------- #

class StreamReader:
    """用 gst-launch 抓取机器人 RTP/H264 流并输出最新一帧 BGR。

    注意：UDP 单播 + SO_REUSEADDR 时，同一端口的两个接收者由内核随机投递，
    因此采集前必须关闭 GUI 里的对应视频窗口（GUI 本体可继续开着控制机械臂）。
    """

    def __init__(self, port: int = 5001, warmup: int = 15, timeout_s: float = 5.0):
        self.port = port
        cmd = ["gst-launch-1.0", "-q", "udpsrc", f"port={port}", "!",
               "application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96", "!",
               "rtph264depay", "!", "avdec_h264", "!", "videoconvert", "!",
               "video/x-raw,format=BGR", "!", "videoflip", "method=clockwise", "!",
               "filesink", "location=/dev/stdout"]
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                     bufsize=0, start_new_session=True)
        os.set_blocking(self.proc.stdout.fileno(), False)
        self._buf = b""
        self._warmup = warmup
        self._timeout_s = timeout_s
        self._deadline = time.monotonic() + timeout_s
        self._last_frame = None

    def _poll(self):
        if self.proc.poll() is not None:
            err = self.proc.stderr.read().decode(errors="replace")[-400:]
            raise RuntimeError(
                f"gst 进程退出（码 {self.proc.returncode}），端口 {self.port} 可能被占用"
                f"（GUI 的 img 视频窗口未关？）或机器人未推流。stderr: {err}")

    def read_frame(self):
        """返回最新一帧 (720,1280,3) uint8 BGR；超时未收到数据返回 None。"""
        while True:
            self._poll()
            r, _, _ = select.select([self.proc.stdout], [], [], 0.2)
            if r:
                chunk = os.read(self.proc.stdout.fileno(), 1 << 20)
                if not chunk:
                    return None
                self._buf += chunk
                n = len(self._buf) // FRAME_BYTES
                if n:
                    # 只取最新完整帧，丢弃积压
                    frame = np.frombuffer(
                        self._buf[(n - 1) * FRAME_BYTES:n * FRAME_BYTES],
                        np.uint8).reshape(FRAME_H, FRAME_W, 3)
                    self._buf = self._buf[n * FRAME_BYTES:]
                    self._deadline = time.monotonic() + self._timeout_s
                    if self._warmup > 0:
                        self._warmup -= 1
                        continue
                    self._last_frame = frame
                    return frame
            elif time.monotonic() > self._deadline:
                return None

    def close(self):
        try:
            os.killpg(self.proc.pid, signal.SIGINT)
            self.proc.wait(timeout=5)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(self.proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


# --------------------------------------------------------------------------- #
# 真机关节状态
# --------------------------------------------------------------------------- #

def read_arm_state():
    """读取 /dev/shm 真机关节反馈，返回 {joint_name: rad}；桥未运行/数据未就绪返回 None。"""
    try:
        fd = os.open(SHM_STATE_FILE, os.O_RDONLY)
    except OSError:
        return None
    try:
        if os.fstat(fd).st_size < SHM_STATE_SIZE:
            return None
        m = mmap.mmap(fd, SHM_STATE_SIZE, mmap.MAP_SHARED, mmap.PROT_READ)
        m.seek(0)
        vals = struct.unpack("f" * len(SHM_JOINT_NAMES), m.read(SHM_STATE_SIZE))
        return dict(zip(SHM_JOINT_NAMES, vals))
    except (ValueError, OSError):
        return None
    finally:
        try:
            m.close()
        except UnboundLocalError:
            pass
        os.close(fd)


# 记录时头部偏离参考位超过此值（rad）→ 该记录求解时排除
HEAD_LIMIT_RAD = 0.03  # ~1.7°


def head_ref_of(entry):
    """记录的标定参考位 (pitch, yaw, waist) 弧度；旧版记录无 ref 字段 → 按 0 回退，
    无 waist_yaw_ref → 返回 None（不参与腰部门控）。"""
    hp = float(entry["head_pitch_ref"]) if "head_pitch_ref" in entry else 0.0
    hy = float(entry["head_yaw_ref"]) if "head_yaw_ref" in entry else 0.0
    rw = float(entry["waist_yaw_ref"]) if "waist_yaw_ref" in entry else None
    return hp, hy, rw


# --------------------------------------------------------------------------- #
# 正运动学（URDF 解析，numpy/scipy 实现）
# --------------------------------------------------------------------------- #

def _rpy_matrix(rpy):
    """URDF rpy 约定：R = Rz(yaw) @ Ry(pitch) @ Rx(roll)。"""
    r, p, y = rpy
    return Rotation.from_euler("ZYX", [y, p, r]).as_matrix()


@lru_cache(maxsize=2)
def _load_chain(side: str):
    """返回 [(xyz, R_origin, axis), ...]，按 ARM_CHAINS 顺序。"""
    tree = ET.parse(URDF_FILE)
    joints = {j.get("name"): j for j in tree.iter("joint")}
    chain = []
    for name in ARM_CHAINS[side]:
        j = joints[name]
        origin = j.find("origin")
        xyz = np.array([float(v) for v in origin.get("xyz", "0 0 0").split()])
        rpy = np.array([float(v) for v in origin.get("rpy", "0 0 0").split()])
        axis = np.array([float(v) for v in j.find("axis").get("xyz").split()])
        chain.append((xyz, _rpy_matrix(rpy), axis))
    return chain


def fk_torso(side: str, q: dict):
    """躯干系 → 机械臂末端（wrist_roll_link 沿局部 X 偏移 ee_offset_x）的 4x4 变换。

    q: {joint_name: rad}，只需包含该侧 5 个关节。
    基座为 waist_yaw=0 时的 pelvis 系（waist_yaw 关节 origin 为 0，两系重合），
    与官方 IK 的 FK 约定一致；头部关节不参与。
    """
    T = np.eye(4)
    for name, (xyz, R0, axis) in zip(ARM_CHAINS[side], _load_chain(side)):
        T = T @ np.vstack([np.hstack([R0, xyz.reshape(3, 1)]), [0, 0, 0, 1]])
        a = np.array(axis, dtype=float)
        T = T @ np.vstack([np.hstack([Rotation.from_rotvec(a * q[name]).as_matrix(),
                                      np.zeros((3, 1))]), [0, 0, 0, 1]])
    T = T @ np.array([[1, 0, 0, EE_OFFSET_X],
                      [0, 1, 0, 0],
                      [0, 0, 1, 0],
                      [0, 0, 0, 1]], dtype=float)
    return T


# --------------------------------------------------------------------------- #
# 鱼眼 PnP（ArUco）
# --------------------------------------------------------------------------- #

def marker_obj_points(marker_len: float):
    """ArUco 单标记 4 角点的 3D 坐标（标记系，z=0）。

    顺序与 detectMarkers 返回一致：左上、右上、右下、左下。
    """
    h = marker_len / 2.0
    return np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])


def fisheye_pnp(obj_pts, img_pts, K, D):
    """鱼眼相机下的位姿估计（返回 相机系→物体系 的 R、t）。

    cv2.aruco.estimatePoseSingleMarkers 内部走针孔模型，对鱼眼不适用；
    这里用 fisheye.undistortPoints 先投影到归一化平面，再 solvePnP(K=I)。
    """
    pts = np.asarray(img_pts, dtype=np.float32).reshape(-1, 1, 2)
    norm = cv2.fisheye.undistortPoints(pts, K, D, None, np.eye(3)).reshape(-1, 2)
    ok, rvec, tvec = cv2.solvePnP(np.asarray(obj_pts, dtype=np.float64),
                                  norm.astype(np.float64),
                                  np.eye(3), None, flags=cv2.SOLVEPNP_ITERATIVE)
    R, _ = cv2.Rodrigues(rvec)
    return R, tvec.ravel().astype(np.float64), ok


# --------------------------------------------------------------------------- #
# SE3 变换工具
# --------------------------------------------------------------------------- #

def T_from_Rt(R, t):
    T = np.eye(4)
    T[:3, :3] = np.asarray(R, dtype=float)
    T[:3, 3] = np.asarray(t, dtype=float).ravel()
    return T


def inv_T(T):
    T = np.asarray(T, dtype=float)
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def rot_angle_deg(R_a, R_b):
    """两旋转矩阵间的最小旋转角（度）。"""
    R = np.asarray(R_a, dtype=float).T @ np.asarray(R_b, dtype=float)
    c = float(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    return np.rad2deg(np.arccos(c))


def xyz_rpy(T, deg: bool = True):
    """4x4 → (xyz, rpy)，rpy 按 ZYX 提取，deg=True 时角度单位为度。"""
    T = np.asarray(T, dtype=float)
    xyz = T[:3, 3]
    rpy = Rotation.from_matrix(T[:3, :3]).as_euler("ZYX")  # [yaw, pitch, roll]
    if deg:
        rpy = np.rad2deg(rpy)
    return xyz, rpy


def save_T(path: Path, T, label: str):
    """保存 4x4 到 <path>.npy，并写一份人可读 <path>.txt（xyz 米 + rpy 度）。"""
    T = np.asarray(T, dtype=float)
    np.save(str(path), T)
    xyz, rpy = xyz_rpy(T)
    txt = f"{label}\nT (4x4):\n{np.array2string(T, precision=6, suppress_small=True)}\n"
    txt += f"xyz(m): {xyz[0]:.4f} {xyz[1]:.4f} {xyz[2]:.4f}\n"
    txt += f"rpy(deg, ZYX): {rpy[0]:.2f} {rpy[1]:.2f} {rpy[2]:.2f}\n"
    with open(str(path) + ".txt", "w") as f:
        f.write(txt)
    return path


def load_K_D(calib_dir: Path):
    """读取标定结果 fisheye_K.npy / fisheye_D.npy；缺失时抛带引导信息的异常。"""
    Kf = Path(calib_dir) / "fisheye_K.npy"
    Df = Path(calib_dir) / "fisheye_D.npy"
    if not (Kf.exists() and Df.exists()):
        raise FileNotFoundError(
            f"缺少鱼眼内参 {Kf.name}/{Df.name}。请先运行 calibrate_intrinsics.py 完成内参标定。")
    return np.load(str(Kf)), np.load(str(Df))


if __name__ == "__main__":
    # 自检：抓 3 帧全景流并打印形状，另做一次 shm 读取与 FK 自测
    import sys

    r = StreamReader(5001, warmup=10)
    try:
        for i in range(3):
            f = r.read_frame()
            if f is None:
                print("NO FRAME (检查手机 APP 预览页是否开着、GUI 视频窗口是否关闭)")
                sys.exit(1)
            print(f"frame{i}: {f.shape} mean={f.mean():.1f}")
    finally:
        r.close()
    st = read_arm_state()
    if st:
        print("arm_state: L_elbow=%.3f R_elbow=%.3f waist_yaw=%.3f"
              % (st["left_elbow_joint"], st["right_elbow_joint"], st["waist_yaw_joint"]))
    else:
        print("arm_state: None (桥未运行)")
    q = dict(zip(ARM_CHAINS["left"], [0.0, 0.0, 0.0, 0.0, 0.0]))
    print("fk_torso(left, zeros):\n", fk_torso("left", q))
