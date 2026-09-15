#!/usr/bin/env python3


from __future__ import annotations

import json
import logging
import math
import mmap
import os
import select
import shlex
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import yaml
import xml.etree.ElementTree as ET

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config
CONFIG = load_config()


try:
    from src.retargeting.pico_mapping import PicoR1DualArmIK
    _HAS_IK = True
except ImportError:
    _HAS_IK = False
    print("[GUI] WARNING: src.retargeting.pico_mapping not available, Pico teleop will use incremental joint mapping")


try:
    from hand_hardware import (
        HandHardwareManager,
        JOINT_BASE_TO_GHAND_ID,
        JOINT_HW_LIMITS_DEG,
        has_ghand_sdk as _has_ghand_sdk,
        _diag as _ghand_diag,
    )
    HAS_GHAND_SDK = _has_ghand_sdk()
except ImportError:
    HAS_GHAND_SDK = False

from error_analyzer import (
    ErrorAnalyzer,
    GHAND_ERROR_NAMES,
    GHAND_STATE_NAMES,
    SIDE_NAMES,
)


def _diag(msg: str) -> None:
    """Append a diagnostic line to ghand_diag.log (no-op if SDK missing)."""
    if HAS_GHAND_SDK:
        _ghand_diag(msg)


# ---- GHand 错误打印（与 GHand-Python-SDK-V2.0.2/src/ghand/types.py 的
# State/ErrorCode 分析方法一致：错误码 → 可读文本，码表与 error_analyzer.py
# 共用一份，不再出现「只有数字/只有英文异常」难以排查的输出） ----

def _ghand_state_text(state) -> str:
    """SDK 分析方法（types.py State）：状态码 → 可读文本。"""
    try:
        s = int(state)
    except (TypeError, ValueError):
        s = state
    return f"{GHAND_STATE_NAMES.get(s, '未知')}({s})"


def _ghand_error_text(err) -> str:
    """SDK 分析方法（types.py ErrorCode + _ERROR_MESSAGES）：错误码 → 可读文本。"""
    try:
        e = int(err)
    except (TypeError, ValueError):
        e = err
    return f"{GHAND_ERROR_NAMES.get(e, '未知错误')}({e})"


def _describe_exc(exc: BaseException) -> str:
    """异常 → 可读描述（类型名 + 消息；SDK 用 RuntimeError，消息即原因）。"""
    msg = str(exc).strip()
    return f"{type(exc).__name__}: {msg}" if msg else type(exc).__name__

PICO_BOTH_ARM_DELAY = CONFIG.teleop.pico.both_arm_delay

CONFIG_FILE = CONFIG.paths.package.poses_yaml
URDF_FILE = CONFIG.paths.package.urdf
PICO_STATE_FILE = CONFIG.paths.pico.state_file
GLOVE_STATE_FILE = CONFIG.paths.glove.state_file
HW_CONFIG_FILE = CONFIG.paths.package.hw_config
RECORDINGS_DIR = CONFIG.paths.package.recordings_real
VIDEO_CONFIG_FILE = PACKAGE_ROOT / "config" / "r1ghand_video.json"
VIDEO_STREAM_LABELS = {"img": "img全景", "left": "左目", "right": "右目",
                       "depth": "深度图"}
HEAD_REF_FILE = (Path(__file__).resolve().parent / "hand_eye_calib"
                 / "calib" / "head_ref.json")


def _list_ethernet_ifaces() -> list[tuple[str, bool]]:

    out: list[tuple[str, bool]] = []
    try:
        entries = sorted(os.listdir("/sys/class/net"))
    except OSError:
        return out

    for name in entries:
        if not name.startswith(("enx", "eno", "enp", "eth")):
            continue
        is_up = False
        try:
            is_up = Path(f"/sys/class/net/{name}/operstate").read_text().strip() == "up"
        except OSError:
            pass
        out.append((name, is_up))


    out.sort(key=lambda t: (0 if t[0].startswith("enx") else 1, -int(t[1]), t[0]))
    return out


def _detect_default_adapter() -> str:

    ifaces = _list_ethernet_ifaces()
    if not ifaces:
        return ""
    for name, up in ifaces:
        if name.startswith("enx") and up:
            return name
    for name, up in ifaces:
        if up:
            return name
    return ifaces[0][0]


def _load_hw_config() -> dict:

    cfg = {"adapter": _detect_default_adapter(), "slave_offset": 0}
    try:
        if HW_CONFIG_FILE.is_file():
            data = json.loads(HW_CONFIG_FILE.read_text(encoding="utf-8"))
            if isinstance(data, dict):
                if data.get("adapter"):
                    cfg["adapter"] = str(data["adapter"])
                try:
                    cfg["slave_offset"] = int(data.get("slave_offset", 0))
                except (TypeError, ValueError):
                    pass
    except Exception as e:
        print(f"[HW] load hw config failed: {e}")
    return cfg


def _save_hw_config(adapter: str, slave_offset: int) -> None:

    try:
        HW_CONFIG_FILE.parent.mkdir(parents=True, exist_ok=True)
        HW_CONFIG_FILE.write_text(
            json.dumps({"adapter": adapter, "slave_offset": int(slave_offset)},
                       ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
    except Exception as e:
        print(f"[HW] save hw config failed: {e}")


def _load_video_config() -> dict:

    cfg = {
        "ports": {"img": 5001, "left": 5002, "right": 5003, "depth": 5000},
    }
    try:
        if not VIDEO_CONFIG_FILE.is_file():
            VIDEO_CONFIG_FILE.parent.mkdir(parents=True, exist_ok=True)
            VIDEO_CONFIG_FILE.write_text(
                json.dumps(cfg, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
            return cfg
        data = json.loads(VIDEO_CONFIG_FILE.read_text(encoding="utf-8"))
        if isinstance(data, dict):
            ports = data.get("ports")
            if isinstance(ports, dict):
                for key in ("img", "left", "right", "depth"):
                    try:
                        cfg["ports"][key] = int(ports.get(key, cfg["ports"][key]))
                    except (TypeError, ValueError):
                        pass
    except Exception as e:
        print(f"[VIDEO] load video config failed: {e}")
    return cfg


GLOVE_TYPE_OFF = "关闭"
GLOVE_TYPE_IO = "IO 手套 (ghand-io)"
GLOVE_TYPE_MANUS = "Manus 手套"
GLOVE_TYPE_QN = "启能手套"
RUN_GLOVE_SH = CONFIG.paths.package.run_glove_sh
MANUS_BIN = CONFIG.paths.sdk.manus_bin
MANUS_BUILD_DIR = CONFIG.paths.sdk.manus_build_dir


GLOVE_JOINT_BASES = list(CONFIG.assets.hand_base_joints)

GLOVE_MIRROR_JOINTS = tuple(CONFIG.assets.glove_mirror_joints)


MANUS_UDP_PORTS = dict(CONFIG.teleop.manus.udp_ports)
MANUS_ACTIVE_JOINTS = list(CONFIG.assets.manus_active_joints)

# 启能手套：GUI 直读手套 UDP 原始流（GHand-Python-SDK-V2.0.2 教程
# 08.glove_control.py 的通路，不再启动 05_qn_viewer_teleop 二进制），
# 解析出的关节写进 _manus_joints/_manus_last，镜像/转发/遥操链路与 Manus 共用。
QN_GLOVE_UDP_IP = CONFIG.teleop.qnbot.glove_udp_ip
QN_GLOVE_UDP_PORT = CONFIG.teleop.qnbot.glove_udp_port


def _qn_parse_glove(data: bytes) -> dict[str, dict[str, float]]:
    """启能手套 UDP 原始流 → {"left"/"right": {base 关节名: 弧度}}。

    与 GHand-Python-SDK-V2.0.2/examples/tutorial/08.glove_control.py 同一数据
    格式与关节映射：逗号分隔数值（首项为包头，其后 ≥192 个浮点），右手数据
    在索引 6..95、左手在 102..191（每只手 25 值：拇指 9 = mcp/pip/dip ×
    bend/sway/roll，四指各 4 = mcp/pip × bend/sway）；换算/限幅与教程逐条
    一致（角度 → 弧度），输出直接进 GUI 遥操链路。
    """
    items = data.decode("ascii", errors="ignore").split(",")
    if len(items) <= 1:
        return {}

    def _num(x):
        try:
            return float(x)
        except (TypeError, ValueError):
            return float("nan")

    vals = [_num(x) for x in items[1:]]
    if len(vals) < 192:
        return {}

    def _clip(v, lo, hi):
        return max(lo, min(v, hi))

    def _map_hand(base_idx):
        # 25 值索引：拇指 mcp/pip/dip × bend/sway/roll，四指 mcp/pip × bend/sway
        idx = [base_idx + off for off in (
            10, 9, 11, 16, 15, 17, 22, 21, 23,      # 拇指
            28, 27, 34, 33,                          # 食指
            46, 45, 52, 51,                          # 中指
            64, 63, 70, 69,                          # 无名指
            82, 81, 88, 87)]                         # 小指
        g = [vals[k] for k in idx]
        if not all(math.isfinite(v) for v in g):
            return {}
        t, i, m, r, p = g[:9], g[9:13], g[13:17], g[17:21], g[21:25]
        deg = {
            "thumb_mcp": _clip(t[3], 0, 75),          # 拇指 pip bend
            "thumb_tmc_fe": _clip(t[0] - 40, 0, 55),  # 拇指 mcp bend - 40
            "thumb_tmc_aa": _clip(-(t[2] + t[5] + t[8]) - 85, 0, 90),
            "thumb_tmc_ps": _clip(-t[7], -30, 60),    # 拇指 -dip sway
            "index_pip": _clip(i[2], 0, 75),
            "index_mcp": _clip(i[0], 0, 70),
            "ff_mcp_aa": _clip(i[1] + i[3], -15, 15),
            "middle_pip": _clip(m[2], 0, 75),
            "middle_mcp": _clip(m[0], 0, 70),
            "ring_pip": _clip(r[2], 0, 75),
            "ring_mcp": _clip(r[0], 0, 70),
            "little_pip": _clip(p[2], 0, 75),
            "little_mcp": _clip(p[0], 0, 70),
        }
        return {base: math.radians(v) for base, v in deg.items()}

    return {"right": _map_hand(0), "left": _map_hand(96)}

# GHand Native Viewer（ghand-manus-teleop-cpp 的 OpenGL 查看器）不连硬件，只监听
# UDP 收 GHND 关节包；其默认端口 15000/15001 已被本 GUI 占用（收 Manus 桥数据），
# 因此 GUI 把收到的关节包转发到 15002/15003，viewer 以 --port 对应端口启动。
MANUS_VIEWER_PORTS = dict(CONFIG.teleop.manus.viewer_ports)
GHAND_VIEWER_EXE = CONFIG.teleop.manus.viewer_exe
GHAND_VIEWER_URDFS = {
    "left": CONFIG.teleop.manus.viewer_urdf_left,
    "right": CONFIG.teleop.manus.viewer_urdf_right,
}


SHM_CMD_NAME   = CONFIG.hardware.shm.cmd_name
SHM_STATE_NAME = CONFIG.hardware.shm.state_name
SHM_CMD_SIZE   = CONFIG.hardware.shm.cmd_size
SHM_STATE_SIZE = CONFIG.hardware.shm.state_size
SHM_JOINT_COUNT = CONFIG.hardware.shm.joint_count
# 头部零点偏移 shm(2×f32: pitch_off, yaw_off)。旧 config 无此键时回退默认名。
SHM_HEADOFF_NAME = getattr(CONFIG.hardware.shm, "headoff_name", "/r1ghand_bridge_headoff")
SHM_HEADOFF_SIZE = getattr(CONFIG.hardware.shm, "headoff_size", 8)
# state shm 176B 布局(q|dq|tau|pad4|t_ns|seq，见 r1_arm_json_bridge.cpp R1StateShm)：
# 新鲜度心跳 = 末尾 seq(u64，桥每拍自增)，偏移 13*3*4 + 4 + 8 = 168
SHM_STATE_SEQ_OFF = SHM_JOINT_COUNT * 3 * 4 + 4 + 8
HOME_Q_FILE = CONFIG.paths.runtime.home_q_file  # 设置原点后持久化（含腰 yaw）
_shm_cmd_fd: int | None = None
_shm_cmd: mmap.mmap | None = None
_shm_state_fd: int | None = None
_shm_state: mmap.mmap | None = None
_shm_counter: int = 0
_shm_targets: list[float] = [0.0] * SHM_JOINT_COUNT
_arm_targets_valid: bool = False  # 只有成功从真机状态对齐过一次，才允许下发 shm 目标

def _init_shm() -> None:

    global _shm_cmd_fd, _shm_cmd, _shm_state_fd, _shm_state, _shm_targets, _arm_targets_valid
    try:
        # 尺寸已正确时不要 ftruncate：它会刷新 state 文件的 mtime，
        # 破坏“桥是否还在 2kHz 写状态”的新鲜度判断（见 _state_is_fresh）。
        _shm_cmd_fd = os.open("/dev/shm" + SHM_CMD_NAME, os.O_RDWR | os.O_CREAT)
        if os.fstat(_shm_cmd_fd).st_size != SHM_CMD_SIZE:
            os.ftruncate(_shm_cmd_fd, SHM_CMD_SIZE)
        _shm_cmd = mmap.mmap(_shm_cmd_fd, SHM_CMD_SIZE, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
        _shm_state_fd = os.open("/dev/shm" + SHM_STATE_NAME, os.O_RDWR | os.O_CREAT)
        if os.fstat(_shm_state_fd).st_size != SHM_STATE_SIZE:
            os.ftruncate(_shm_state_fd, SHM_STATE_SIZE)
        _shm_state = mmap.mmap(_shm_state_fd, SHM_STATE_SIZE, mmap.MAP_SHARED, mmap.PROT_READ)
        _shm_targets = [0.0] * SHM_JOINT_COUNT
        _arm_targets_valid = False
    except Exception as e:
        print(f"[shm] init failed: {e}")

def _cleanup_shm() -> None:

    global _shm_cmd, _shm_cmd_fd, _shm_state, _shm_state_fd
    for m in (_shm_cmd, _shm_state):
        if m: m.close()
    for fd in (_shm_cmd_fd, _shm_state_fd):
        if fd is not None: os.close(fd)
    _shm_cmd = _shm_state = None
    _shm_cmd_fd = _shm_state_fd = None

def _flush_shm(mode: int = 1) -> None:

    global _shm_counter
    if _shm_cmd is None:
        return
    _shm_counter += 1
    _shm_cmd.seek(0)
    _shm_cmd.write(struct.pack('ii' + 'f' * SHM_JOINT_COUNT, mode, _shm_counter, *_shm_targets))


def _request_pico_hold_both() -> None:

    try:
        Path("/tmp/r1_pico_cmd.json").write_text(
            json.dumps({"action": "hold_both"}), encoding="utf-8")
    except Exception:
        pass


def _request_pico_arm_both() -> None:

    try:
        Path("/tmp/r1_pico_cmd.json").write_text(
            json.dumps({"action": "arm_both"}), encoding="utf-8")
    except Exception:
        pass


PICO_TARGET_IP_DEFAULT = CONFIG.teleop.pico.target_ip
PICO_PC_IP_DEFAULT = CONFIG.teleop.pico.pc_ip


def _ping_ip(ip: str, iface: str | None = None, count: int = 2,
             timeout_s: float = 2.0) -> bool:

    cmd = ["ping", "-n", "-c", str(count), "-W", str(int(timeout_s))]
    if iface:
        cmd += ["-I", iface]
    cmd.append(ip)
    try:
        r = subprocess.run(cmd, capture_output=True, text=True,
                           timeout=timeout_s * count + 5)
        return r.returncode == 0
    except Exception:
        return False


def _list_up_ipv4_ifaces() -> list[str]:

    ifaces: list[str] = []
    try:
        out = subprocess.run(["ip", "-o", "-4", "addr", "show"],
                             capture_output=True, text=True, timeout=5).stdout
        for line in out.splitlines():
            parts = line.split()
            if len(parts) >= 4 and parts[1] != "lo" and parts[1] not in ifaces:
                ifaces.append(parts[1])
    except Exception:
        pass
    return ifaces

def write_arm_shm(joint_name: str, rad: float, quiet: bool = False) -> None:

    idx = _R1_SHM_JOINT_IDX.get(joint_name, -1)
    if idx < 0:
        return
    rad = max(-3.8, min(3.8, rad))
    _shm_targets[idx] = rad
    _flush_shm()
    if not quiet:
        print(f"[GUI] shm → {joint_name} idx={idx} val={rad:.4f}")


def read_arm_shm_state() -> dict[str, float] | None:

    if _shm_state is None:
        return None
    try:
        _shm_state.seek(0)
        # 只解包前 13 个 float(q 前缀)；尾部 dq|tau|t_ns|seq 由 _state_is_fresh 读取
        values = struct.unpack('f' * SHM_JOINT_COUNT,
                               _shm_state.read(SHM_JOINT_COUNT * 4))
        idx_to_name = {v: k for k, v in _R1_SHM_JOINT_IDX.items()}
        return {idx_to_name[i]: values[i] for i in range(13) if i in idx_to_name}
    except Exception as e:
        print(f"[shm] read state failed: {e}")
        return None

def _write_head_off(p: float, y: float) -> bool:
    """写头部零点偏移 shm(2×f32)。桥读到后：状态对外报 q−off、cmd 目标 q+off。

    桥每次启动都会把偏移清零（上电零点每次可能不同），所以本函数
    只负责「本次会话内」的偏移；标定流程见 R1GHandDirectGUI._head_zero_calib。
    """
    try:
        fd = os.open("/dev/shm" + SHM_HEADOFF_NAME, os.O_RDWR | os.O_CREAT)
        if os.fstat(fd).st_size != SHM_HEADOFF_SIZE:
            os.ftruncate(fd, SHM_HEADOFF_SIZE)
        m = mmap.mmap(fd, SHM_HEADOFF_SIZE, mmap.MAP_SHARED,
                      mmap.PROT_READ | mmap.PROT_WRITE)
        m.seek(0)
        m.write(struct.pack('ff', float(p), float(y)))
        m.close()
        os.close(fd)
        return True
    except OSError as e:
        print(f"[shm] write headoff failed: {e}")
        return False

def _state_is_fresh(max_age_s: float = 1.0) -> bool:
    """桥以 2kHz 更新 state shm，并在末尾 seq(u64) 每拍自增。

    不能用文件 mtime 判断：mmap 写不更新 tmpfs 的 mtime（实测确认），
    旧实现导致新鲜度校验在桥启动 1 秒后永远失败。seq 两次读数
    不等 ⇒ 桥还在写。防止把“上一次会话留下的旧位姿”当成当前
    真机位姿下发 → 机器人甩动。

    注意：旧版 56B 布局的“心跳”是第 14 个 float@52；新版 176B 布局
    里 52 是 dq[0]，若按旧偏移读会把静止手臂误判为心跳缺失。
    """
    try:
        if _shm_state is not None and SHM_STATE_SIZE >= SHM_STATE_SEQ_OFF + 8:
            _shm_state.seek(SHM_STATE_SEQ_OFF)
            b1 = _shm_state.read(8)
            time.sleep(0.12)
            _shm_state.seek(SHM_STATE_SEQ_OFF)
            b2 = _shm_state.read(8)
            if len(b1) == 8 and len(b2) == 8:
                h1 = struct.unpack('<Q', b1)[0]
                h2 = struct.unpack('<Q', b2)[0]
                return h1 != h2
        # 旧版桥（无 seq 槽，state 仍为 52/56 字节）：退回 mtime 判断
        age = time.time() - os.stat("/dev/shm" + SHM_STATE_NAME).st_mtime
        return age < max_age_s
    except (OSError, struct.error):
        return False

def _read_state_seq() -> int | None:
    """单次读桥心跳 seq（不 sleep，供 20ms 定时器用）。None = 读不到（旧桥/无 shm）。"""
    try:
        if _shm_state is not None and SHM_STATE_SIZE >= SHM_STATE_SEQ_OFF + 8:
            _shm_state.seek(SHM_STATE_SEQ_OFF)
            b = _shm_state.read(8)
            if len(b) == 8:
                return struct.unpack('<Q', b)[0]
    except (OSError, struct.error):
        pass
    return None


def write_arm_shm_off() -> None:

    global _shm_counter
    if _shm_cmd is None:
        return
    _shm_counter += 1
    _shm_cmd.seek(0)
    _shm_cmd.write(struct.pack('ii', 0, _shm_counter))


def _quat_conjugate_xyzw(q):

    return [-q[0], -q[1], -q[2], q[3]]

def _quat_multiply_xyzw(a, b):

    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [
        aw*bx + ax*bw + ay*bz - az*by,
        aw*by - ax*bz + ay*bw + az*bx,
        aw*bz + ax*by - ay*bx + az*bw,
        aw*bw - ax*bx - ay*by - az*bz,
    ]

def _quat_to_euler_zyx_xyzw(q):

    x, y, z, w = q

    sinr_cosp = 2.0 * (w*x + y*z)
    cosr_cosp = 1.0 - 2.0 * (x*x + y*y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w*y - z*x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi/2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w*z + x*y)
    cosy_cosp = 1.0 - 2.0 * (y*y + z*z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return [yaw, pitch, roll]


class PicoTeleopController:


    LEFT_JOINT_IDX  = [0, 1, 2, 3, 4]
    RIGHT_JOINT_IDX = [5, 6, 7, 8, 9]
    LEFT_JOINT_NAMES = [
        "left_shoulder_pitch", "left_shoulder_roll", "left_shoulder_yaw",
        "left_elbow", "left_wrist_roll",
    ]
    RIGHT_JOINT_NAMES = [
        "right_shoulder_pitch", "right_shoulder_roll", "right_shoulder_yaw",
        "right_elbow", "right_wrist_roll",
    ]

    def __init__(self, state_file: Path = PICO_STATE_FILE):
        self.state_file = state_file
        self.left_active = False
        self.right_active = False
        self._left_anchor_pos: list[float] | None = None
        self._left_anchor_quat: list[float] | None = None
        self._right_anchor_pos: list[float] | None = None
        self._right_anchor_quat: list[float] | None = None
        self.gain_pos = 1.5
        self.gain_rot = 0.5
        self.deadzone_pos_m = 0.01
        self.deadzone_rot_rad = 0.03
        self.max_delta_per_tick = 0.03


        self.shoulder_yaw_limit = 0.5
        self._last_data_ts = 0.0
        self.data_timeout = 0.5

    def read_state(self) -> dict | None:

        try:
            if not self.state_file.is_file():
                return None
            raw = self.state_file.read_text(encoding="utf-8")
            state = json.loads(raw)
            ts = state.get("timestamp", 0)
            if time.time() - ts > self.data_timeout:
                return None
            self._last_data_ts = ts
            return state
        except Exception:
            return None

    def update(self, current_joints: list[float]) -> dict:

        state = self.read_state()
        result = {"left": None, "right": None}
        if state is None:
            self._deactivate("left")
            self._deactivate("right")
            return result

        for side in ("left", "right"):
            ctrl = state.get(side, {})
            if not ctrl.get("tracking_valid"):
                self._deactivate(side)
                continue
            active = ctrl.get("active", False)
            if not active:
                self._deactivate(side)
                continue

            pos = ctrl.get("position")
            quat = ctrl.get("orientation")
            if pos is None or quat is None or len(pos) < 3 or len(quat) < 4:
                self._deactivate(side)
                continue

            self._ensure_active(side, pos, quat)
            deltas = self._compute_deltas(side, pos, quat)
            if deltas is None:
                continue

            idxs = self.LEFT_JOINT_IDX if side == "left" else self.RIGHT_JOINT_IDX
            targets = []
            for i, di in enumerate(deltas):
                curr = current_joints[idxs[i]] if idxs[i] < len(current_joints) else 0.0
                tgt = curr + di
                if i == 2:
                    tgt = max(-self.shoulder_yaw_limit,
                              min(self.shoulder_yaw_limit, tgt))
                else:
                    tgt = max(-3.14, min(3.14, tgt))
                targets.append(tgt)
            result[side] = targets

        return result

    def _deactivate(self, side: str):
        if side == "left":
            self.left_active = False
            self._left_anchor_pos = None
            self._left_anchor_quat = None
        else:
            self.right_active = False
            self._right_anchor_pos = None
            self._right_anchor_quat = None

    def _ensure_active(self, side: str, pos, quat):
        if side == "left":
            if not self.left_active:
                self.left_active = True
                self._left_anchor_pos = list(pos[:3])
                self._left_anchor_quat = list(quat[:4])
        else:
            if not self.right_active:
                self.right_active = True
                self._right_anchor_pos = list(pos[:3])
                self._right_anchor_quat = list(quat[:4])

    def _compute_deltas(self, side: str, pos, quat) -> list[float] | None:

        anchor_pos = self._left_anchor_pos if side == "left" else self._right_anchor_pos
        anchor_quat = self._left_anchor_quat if side == "left" else self._right_anchor_quat
        if anchor_pos is None or anchor_quat is None:
            return None


        dx = pos[0] - anchor_pos[0]
        dy = pos[1] - anchor_pos[1]
        dz = pos[2] - anchor_pos[2]
        robot_dx = -dz
        robot_dy = -dx
        robot_dz =  dy


        anchor_conj = _quat_conjugate_xyzw(anchor_quat)
        delta_quat = _quat_multiply_xyzw(list(quat[:4]), anchor_conj)
        euler = _quat_to_euler_zyx_xyzw(delta_quat)


        rd = [robot_dx, robot_dy, robot_dz]
        for i in range(3):
            if abs(rd[i]) < self.deadzone_pos_m:
                rd[i] = 0.0
        yaw, pitch, roll = euler
        if abs(yaw)  < self.deadzone_rot_rad: yaw = 0.0
        if abs(roll) < self.deadzone_rot_rad: roll = 0.0


        sign = 1.0 if side == "right" else -1.0
        deltas = [
            rd[0] * self.gain_pos,
            rd[1] * self.gain_pos * sign,
            yaw   * self.gain_rot * sign,
            rd[2] * self.gain_pos,
            roll  * self.gain_rot * sign,
        ]


        md = self.max_delta_per_tick
        for i in range(5):
            if   deltas[i] >  md: deltas[i] =  md
            elif deltas[i] < -md: deltas[i] = -md

        return deltas


_R1_SHM_JOINT_IDX = dict(CONFIG.hardware.shm.joint_idx)


R1_ARM_JOINTS = list(CONFIG.hardware.shm.joint_idx.keys())

LEFT_HAND_JOINTS = list(CONFIG.assets.hand_left_joints)

RIGHT_HAND_JOINTS = list(CONFIG.assets.hand_right_joints)


HAND_JOINT_NAMES = LEFT_HAND_JOINTS + RIGHT_HAND_JOINTS

LEFT_CURL_JOINTS = list(CONFIG.assets.curl_left_joints)

RIGHT_CURL_JOINTS = list(CONFIG.assets.curl_right_joints)


HAND_HW_LIMITS_DEG: dict[str, tuple[float, float]] = {
    k: CONFIG.hardware.hw_limits_deg[k]
    for k in CONFIG.assets.hand_base_joints
}
HAND_HW_LIMITS_RAD: dict[str, tuple[float, float]] = {
    k: (math.radians(v[0]), math.radians(v[1]))
    for k, v in HAND_HW_LIMITS_DEG.items()
}


R1_SDK_JOINT_NAMES = list(CONFIG.hardware.shm.joint_idx.keys())


_FIXED_HOME_Q: list[float] = [
    0.0563,
    0.0558,
    0.0314,
    1.4477,
    0.0188,
    0.0496,
    -0.0308,
    0.0124,
    1.4581,
    -0.0187,
    -0.0479,
    0.0238,
    -1.5928,
]


def load_joint_limits(urdf_path: Path) -> dict[str, tuple[float, float]]:
    if not urdf_path.exists():
        return {}
    root = ET.parse(urdf_path).getroot()
    limits = {}
    for joint in root.findall("joint"):
        name = joint.get("name")
        limit = joint.find("limit")
        if limit is None or name is None:
            continue
        limits[name] = (
            float(limit.get("lower", "-3.14159265")),
            float(limit.get("upper", "3.14159265")),
        )
    return limits




class R1GHandDirectGUI:


    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("R1 + GHand5 双臂灵巧手控制")
        self.limits = load_joint_limits(URDF_FILE)

        self.limits["head_pitch_joint"] = (-0.6283, 0.6283)
        # 与桥 LIMIT_HI/LO 对齐(±1.8326)：桥才是下发真机的最终限制，
        # 滑块范围超过桥限位时，拖过去桥会截断、真机不动而滑块照走 → 看起来"没同步"。
        self.limits["head_yaw_joint"]   = (-1.8326, 1.8326)
        self.config = yaml.safe_load(CONFIG_FILE.read_text(encoding="utf-8")) \
            if CONFIG_FILE.exists() else {}

        self.sliders: dict[str, tk.Scale] = {}
        self.slider_vars: dict[str, tk.DoubleVar] = {}
        self.targets: dict[str, float] = {}
        self._dragging: set = set()
        self._grip_updating = False
        self._programmatic = False
        self._last_grip_left = 0.0
        self._last_grip_right = 0.0
        self._slider_base: dict[str, float] = {}


        self.arm_sync_enabled = False
        self.hand_hw_enabled = False
        self._last_dragged_arm_joint: str | None = None
        # 持续同步用：上次读到的桥心跳 seq + 连续无心跳计数（20ms/拍）
        self._last_state_seq: int | None = None
        self._seq_stale_ticks = 0
        self._had_state_heartbeat = False   # 是否见过桥的真实心跳（区分"没跑过"与"中途断"）
        self._heartbeat_died = False        # 心跳中断锁存：置位后必须重新勾选同步


        self._pico_ctrl = PicoTeleopController()
        self._pico_ik: PicoR1DualArmIK | None = None
        self._pico_enabled = False
        self._pico_stopping = False
        self._pico_paused = False
        self._pico_both_mode = False
        self._pico_original_q: list[float] | None = list(_FIXED_HOME_Q[:10])
        self._pico_original_waist_yaw: float = 0.0
        self._pico_waist_yaw: float = 0.0
        self._pico_waist_step = 0.1
        self._rbtn_a_prev = False
        self._rbtn_b_prev = False
        # 返回原点时腰是否参与恢复：仅当"成功同步过真机腰"或"有持久化原点(含腰)"
        # 时才为真。防止用 0.0 默认值驱动腰 → 躯干被误转 ~91°。
        self._pico_waist_restore = False
        self._pico_waist_synced = False
        self._saved_home_waist: float | None = None

        self._home_q: list[float] | None = list(_FIXED_HOME_Q[:10])
        self._load_home_file()
        self._pico_timer_id: str | None = None
        self._lp_trigger_held = False
        self._lp_trigger_since: float | None = None
        self._lp_trigger_fired = False
        self._lp_trigger_hold_sec = 1.0

        self._lp_rec_trigger_held = False
        self._lp_rec_trigger_since: float | None = None
        self._lp_rec_trigger_fired = False
        self._pico_bridge_proc: subprocess.Popen | None = None
        self._pico_selfcheck_running = False
        self._pico_recording = False
        self._pico_rec_file: Path | None = None
        self._pico_rec_fh = None
        self._pico_rec_frames = 0
        self._pico_rec_timer_id: str | None = None
        self._pico_rec_paused = False
        self._pico_play_target = tk.StringVar(value="both")
        self._pico_playing = False
        self._pico_play_frames: list[list[float]] = []
        self._pico_play_hand_frames: list[list[float] | None] = []
        self._pico_play_index = 0
        self._pico_play_speed = 1.0
        self._pico_play_looping = False


        self._glove_enabled = False
        self._glove_timer_id: str | None = None
        self._glove_type = GLOVE_TYPE_OFF
        self._glove_proc: subprocess.Popen | None = None
        self._glove_proc_kind: str | None = None

        self._manus_udp_thread: threading.Thread | None = None
        self._manus_udp_stop = threading.Event()
        self._manus_udp_lock = threading.Lock()
        self._manus_joints: dict[str, dict[str, float]] = {"left": {}, "right": {}}
        self._manus_last: dict[str, float] = {"left": 0.0, "right": 0.0}

        # 启能手套：一个 UDP 接收线程直读手套原始流（V2.0.2 教程通路），
        # 解析出的关节写进 _manus_joints/_manus_last，共用 Manus 遥操链路。
        self._qn_udp_thread: threading.Thread | None = None
        self._qn_udp_stop = threading.Event()

        self._viewer_sock: socket.socket | None = None
        self._viewer_procs: dict[str, subprocess.Popen | None] = {"left": None, "right": None}
        self._viewer_btn: dict[str, ttk.Button] = {}
        # 每侧模型窗口每会话最多自动弹一次；转发计数写进 [UDP] 诊断日志
        self._viewer_launched: dict[str, bool] = {"left": False, "right": False}
        self._viewer_fwd: dict[str, int] = {"left": 0, "right": 0}

        self._glove_map: dict[str, str | None] = {"left": "left", "right": "right"}
        self._glove_bridge_seen = False
        self._glove_suppress_left = False
        self._glove_suppress_right = False
        self._lbtn_x_prev = False
        self._lbtn_y_prev = False
        self._left_grasp_after_id: str | None = None
        self._left_watch_after_id: str | None = None
        self._left_watch_started: float = 0.0
        self._left_watch_last_sum: float | None = None
        self._left_watch_stable: int = 0


        self._hw_mgr: HandHardwareManager | None = None
        self._hw_enabled: dict[str, bool] = {"left": False, "right": False}
        self._hw_last_send: dict[str, float] = {"left": 0.0, "right": 0.0}
        self._hw_pending: dict[str, bool] = {"left": False, "right": False}
        self._hw_min_interval: float = 1.0 / 30.0

        # 错误分析（核心逻辑在 error_analyzer.py；窗口打开时才惰性创建）
        self._err_analyzer: ErrorAnalyzer | None = None
        self._err_window: tk.Toplevel | None = None
        self._err_after_id: str | None = None
        self._err_paused = False
        _hw_cfg = _load_hw_config()
        self._hw_adapter: str = _hw_cfg["adapter"]
        self._hw_slave_offset: int = _hw_cfg["slave_offset"]


        self._ag_running: set[str] = set()
        self._ag_objects = [
            "cyclinder_piece", "paper_cup", "balloon", "glass_cup",
            "mineral_water_bottle_500ml", "orange", "pen", "smooth_ball",
        ]




        self._video_cfg = _load_video_config()
        self._video_procs: dict[str, subprocess.Popen] = {}
        self._video_btn: dict[str, ttk.Button] = {}
        self._video_status_vars: dict[str, tk.StringVar] = {}
        self._video_status_labels: dict[str, ttk.Label] = {}
        self._video_poll_id: str | None = None


        _init_shm()


        self._setup_signal_handlers()


        # 整页滚动：内容比屏幕高时，靠右侧滚动条 + 滚轮上下翻页
        self._page_canvas = tk.Canvas(self.root, highlightthickness=0)
        self._page_scroll = ttk.Scrollbar(self.root, orient="vertical",
                                          command=self._page_canvas.yview)
        self._page_canvas.configure(yscrollcommand=self._page_scroll.set)
        self._page_scroll.pack(side=tk.RIGHT, fill=tk.Y)
        self._page_canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self._page = ttk.Frame(self._page_canvas)
        self._page_win = self._page_canvas.create_window((0, 0), window=self._page,
                                                         anchor="nw")
        self._page.bind("<Configure>", lambda _e: self._page_canvas.configure(
            scrollregion=self._page_canvas.bbox("all")))
        self._page_canvas.bind("<Configure>", lambda e: self._page_canvas.itemconfigure(
            self._page_win, width=e.width))
        if sys.platform.startswith("win") or sys.platform == "darwin":
            self._page_canvas.bind_all("<MouseWheel>", self._on_page_mousewheel)
        else:
            # Linux X11: 滚轮事件是 Button-4/Button-5
            self._page_canvas.bind_all("<Button-4>", lambda _e:
                                       self._page_canvas.yview_scroll(-3, "units"))
            self._page_canvas.bind_all("<Button-5>", lambda _e:
                                       self._page_canvas.yview_scroll(3, "units"))

        self._build_ui()


        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _on_page_mousewheel(self, event):
        """Windows/macOS 滚轮滚动整页内容（Linux 走 Button-4/5）。"""
        self._page_canvas.yview_scroll(int(-event.delta / 120) * 3, "units")


    def _on_close(self):


        if self._pico_enabled:
            self._pico_enabled = False
        self._pico_stopping = False
        if self._pico_recording:
            try:
                self._pico_stop_recording()
            except Exception:
                pass
        if self._pico_playing:
            self._pico_playing = False
        if self._pico_bridge_proc is not None:
            try:
                self._pico_stop_bridge()
            except Exception:
                pass

        self._stop_glove_pipeline()

        for side, proc in list(self._viewer_procs.items()):
            if proc is not None and proc.poll() is None:
                try:
                    proc.terminate()
                except OSError:
                    pass
        self._viewer_procs = {"left": None, "right": None}

        self._stop_all_video()

        if self._hw_mgr:
            self._hw_mgr.close_all()
        self._hw_enabled["left"] = False
        self._hw_enabled["right"] = False

        if self._err_after_id is not None:
            try:
                self.root.after_cancel(self._err_after_id)
            except Exception:
                pass
            self._err_after_id = None
        if self._err_window is not None:
            try:
                self._err_window.destroy()
            except tk.TclError:
                pass
            self._err_window = None
        if self._err_analyzer is not None:
            self._err_analyzer.stop()
            self._err_analyzer = None

        write_arm_shm_off()
        _cleanup_shm()
        self.root.destroy()


    # ---------------- 错误分析窗口（error_analyzer.py 薄封装） ----------------

    def _err_hand_status(self, side: str):
        """error_analyzer 注入回调：手部状态快照（未连接/未启用返回 None）。"""
        mgr = self._hw_mgr
        if mgr is None or not self._hw_enabled.get(side, False):
            return None
        return mgr.get_hand_status(side)

    def _hand_status_summary(self, side: str) -> str:
        """按 SDK 错误分析方法解码手级+关节级状态，供各处错误打印引用。

        返回一行可读文本，开头必带手名（左手/右手）：状态/错误码（中文+原始
        码值）+ 温度 + 关节级异常（关节名用原始名字，如 thumb_mcp），无反馈时
        说明原因（未连接/订阅未启动），异常本身用 _describe_exc 兜底。
        """
        hand_label = SIDE_NAMES.get(side, side)
        mgr = self._hw_mgr
        if mgr is None:
            return f"{hand_label}: 手硬件管理器未初始化"
        try:
            st = mgr.get_hand_status(side)
        except Exception as exc:
            return f"{hand_label}: 读取手状态失败: {_describe_exc(exc)}"
        if not st:
            return f"{hand_label}: 无反馈数据（未连接/订阅未启动）"
        parts = [f"状态:{_ghand_state_text(st.get('state'))}",
                 f"错误:{_ghand_error_text(st.get('error'))}"]
        temp = st.get("temperature")
        if isinstance(temp, int) and temp > 0:
            parts.append(f"温度:{temp}°C")
        faults = []
        for base, (jstate, jerr) in sorted((st.get("joints") or {}).items()):
            if jerr:
                faults.append(f"{base}:{_ghand_error_text(jerr)}")
            elif jstate != 1:
                faults.append(f"{base}:状态{_ghand_state_text(jstate)}")
        if faults:
            parts.append("关节异常[" + "; ".join(faults) + "]")
        return f"{hand_label}: " + ", ".join(parts)

    def _open_error_window(self):
        if self._err_window is not None and self._err_window.winfo_exists():
            self._err_window.lift()
            return
        if self._err_analyzer is None:
            self._err_analyzer = ErrorAnalyzer(hand_status_cb=self._err_hand_status)
            self._err_analyzer.start()

        win = tk.Toplevel(self.root)
        win.title("错误分析")
        win.geometry("760x480")
        self._err_window = win
        self._err_paused = False

        status_row = ttk.Frame(win)
        status_row.pack(fill=tk.X, padx=6, pady=4)
        self._err_status_var = tk.StringVar(value="运行中")
        self._err_status_label = ttk.Label(status_row, textvariable=self._err_status_var,
                                           foreground="green")
        self._err_status_label.pack(side=tk.LEFT, padx=2)
        ttk.Button(status_row, text="⏸ 暂停",
                   command=self._err_toggle_pause).pack(side=tk.LEFT, padx=2)
        ttk.Button(status_row, text="清除手部故障",
                   command=self._err_clear_hand_faults).pack(side=tk.LEFT, padx=2)
        ttk.Button(status_row, text="关闭",
                   command=self._err_close_window).pack(side=tk.LEFT, padx=2)

        text_frame = ttk.Frame(win)
        text_frame.pack(fill=tk.BOTH, expand=True, padx=6, pady=(0, 6))
        self._err_text = tk.Text(text_frame, wrap="word", state="disabled",
                                 font=("TkDefaultFont", 10))
        sb = ttk.Scrollbar(text_frame, command=self._err_text.yview)
        self._err_text.configure(yscrollcommand=sb.set)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self._err_text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self._err_text.tag_configure("fault", foreground="#c62828")
        self._err_text.tag_configure("warn", foreground="#e65100")
        self._err_text.tag_configure("recover", foreground="#2e7d32")
        self._err_text.tag_configure("info", foreground="#555555")
        self._err_text.tag_configure("op", foreground="#1565c0")
        self._err_text.tag_configure("heartbeat", foreground="#888888")

        win.protocol("WM_DELETE_WINDOW", self._err_close_window)
        self._poll_error_queue()

    def _poll_error_queue(self):
        """after() 轮询消费分析消息（窗口销毁后自动停，仿 _pico_idle_poll）。"""
        win = self._err_window
        if win is None or not win.winfo_exists():
            return
        an = self._err_analyzer
        if an is not None and not self._err_paused:
            for line, tag in an.drain(100):
                self._err_append(line, tag)
        self._err_after_id = win.after(500, self._poll_error_queue)

    def _err_append(self, line: str, tag: str):
        text = self._err_text
        text.configure(state="normal")
        text.insert(tk.END, line + "\n", (tag,))
        # 环形裁剪：超过 500 行删最旧（仿 PICO 桥输出滚动缓冲）
        n = int(text.index("end-1c").split(".")[0])
        if n > 500:
            text.delete("1.0", f"{n - 500 + 1}.0")
        text.see(tk.END)
        text.configure(state="disabled")
        if not self._err_paused:
            self._err_status_var.set(f"运行中 · 最后更新 {time.strftime('%H:%M:%S')}")

    def _err_clear_hand_faults(self):
        an = self._err_analyzer
        mgr = self._hw_mgr
        if an is None:
            return
        if mgr is None:
            an.emit(f"{time.strftime('%H:%M:%S')} 【操作】清除手部故障: "
                    f"手硬件管理器未初始化，跳过", "op")
            return
        for side in ("left", "right"):
            label = "左手" if side == "left" else "右手"
            if not self._hw_enabled.get(side, False):
                an.emit(f"{time.strftime('%H:%M:%S')} 【操作】{label}: 未连接，跳过", "op")
                continue
            try:
                ok = mgr.clear_hand_faults(side)
            except Exception as exc:
                an.emit(f"{time.strftime('%H:%M:%S')} 【操作】{label}: "
                        f"清除故障异常 {_describe_exc(exc)}"
                        f"（{self._hand_status_summary(side)}）", "warn")
                continue
            an.emit(f"{time.strftime('%H:%M:%S')} 【操作】{label}: 清除故障指令"
                    f"{'已发送' if ok else '发送失败'}", "op" if ok else "warn")

    def _err_toggle_pause(self):
        an = self._err_analyzer
        if an is None:
            return
        if self._err_paused:
            an.start()
            self._err_paused = False
            self._err_status_var.set("运行中")
            self._err_status_label.config(foreground="green")
        else:
            an.stop()
            self._err_paused = True
            self._err_status_var.set("已暂停")
            self._err_status_label.config(foreground="darkorange")

    def _err_close_window(self):
        """关窗即停止分析器（分析器生命周期与窗口绑定，重开窗口重建）。"""
        if self._err_after_id is not None:
            try:
                self.root.after_cancel(self._err_after_id)
            except Exception:
                pass
            self._err_after_id = None
        win = self._err_window
        if win is not None:
            try:
                win.destroy()
            except tk.TclError:
                pass
            self._err_window = None
        if self._err_analyzer is not None:
            self._err_analyzer.stop()
            self._err_analyzer = None


    def _on_slider(self, name: str):
        if self._programmatic or self._grip_updating:
            return
        val = self.slider_vars[name].get()
        self.targets[name] = val
        self._slider_base[name] = val

        if name in R1_SDK_JOINT_NAMES:
            self._last_dragged_arm_joint = name

        self._programmatic = True
        self.grip_left_var.set(0.0)
        self.grip_left_label_var.set("L:0%")
        self.grip_right_var.set(0.0)
        self.grip_right_label_var.set("R:0%")
        self._programmatic = False

        if self.arm_sync_enabled and name in R1_SDK_JOINT_NAMES and _arm_targets_valid:
            write_arm_shm(name, val)

        self._schedule_hw_publish(name)

    def _set_head_ref_status(self, text: str, color: str):
        self._head_ref_status_var.set(text)
        self._head_ref_status_label.config(foreground=color)

    def _head_ref_save(self):
        """记住当前头部+腰部关节位置为参考位 → hand_eye_calib/calib/head_ref.json。"""
        st = read_arm_shm_state()
        if not st or all(v == 0.0 for v in st.values()):
            self._set_head_ref_status("读不到真机状态（桥未运行？）", "red")
            print("[HEAD REF] 未保存：读不到真机状态（桥未运行？）。")
            return
        p = float(st["head_pitch_joint"])
        y = float(st["head_yaw_joint"])
        w = float(st["waist_yaw_joint"])
        try:
            HEAD_REF_FILE.parent.mkdir(parents=True, exist_ok=True)
            HEAD_REF_FILE.write_text(json.dumps(
                {"head_pitch": p, "head_yaw": y, "waist_yaw": w,
                 "ts": time.strftime("%Y-%m-%d %H:%M:%S")},
                ensure_ascii=False, indent=2))
        except OSError as e:
            self._set_head_ref_status(f"保存失败: {e}", "red")
            return
        self._set_head_ref_status(
            f"已记住参考位 p={math.degrees(p):+.1f}° y={math.degrees(y):+.1f}° "
            f"w={math.degrees(w):+.1f}°", "green")
        print(f"[HEAD REF] 已记住标定参考位 → {HEAD_REF_FILE.name}: "
              f"p={math.degrees(p):+.1f} y={math.degrees(y):+.1f} w={math.degrees(w):+.1f} deg")

    def _head_ref_go(self):
        """命令头部+腰部回到参考位（读 head_ref.json，经 shm 下发，需勾选「同步真机 R1」）。"""
        if not self.arm_sync_enabled:
            self._set_head_ref_status("请先勾选「同步真机 R1」", "red")
            print("[HEAD REF] 未下发：请先勾选「同步真机 R1」。")
            return
        if not _arm_targets_valid:
            self._set_head_ref_status("同步目标无效（桥未运行？），已禁止下发", "red")
            print("[HEAD REF] 未下发：同步目标无效（桥未运行或状态全零），避免机器人甩动。")
            return
        if not HEAD_REF_FILE.exists():
            self._set_head_ref_status("还没有参考位，先点「记住当前位为参考位」", "red")
            print("[HEAD REF] 未下发：参考位文件不存在。")
            return
        try:
            d = json.loads(HEAD_REF_FILE.read_text(encoding="utf-8"))
            p = float(d["head_pitch"])
            y = float(d["head_yaw"])
            w = float(d["waist_yaw"]) if "waist_yaw" in d else None   # 旧文件缺腰部 → 只回头部
        except (OSError, ValueError, KeyError) as e:
            self._set_head_ref_status("参考位文件解析失败", "red")
            print(f"[HEAD REF] 解析失败: {e}")
            return
        lp, hp = self.limits["head_pitch_joint"]
        ly, hy = self.limits["head_yaw_joint"]
        p = max(lp, min(hp, p))
        y = max(ly, min(hy, y))
        joints = [("head_pitch_joint", p), ("head_yaw_joint", y)]
        if w is not None:
            lw, hw_lim = self.limits.get("waist_yaw_joint", (-3.14, 3.14))
            w = max(lw, min(hw_lim, w))
            joints.append(("waist_yaw_joint", w))
        for name, v in joints:
            write_arm_shm(name, v)
        self._programmatic = True
        try:
            for name, v in joints:
                if name in self.slider_vars:
                    self.slider_vars[name].set(v)
                self.targets[name] = v
                self._slider_base[name] = v
        finally:
            self._programmatic = False
        w_txt = f" w={math.degrees(w):+.1f}°" if w is not None else ""
        self._set_head_ref_status(
            f"已命令回参考位 p={math.degrees(p):+.1f}° y={math.degrees(y):+.1f}°{w_txt}",
            "green")
        print(f"[HEAD REF] 已命令回标定参考位: p={math.degrees(p):+.1f} "
              f"y={math.degrees(y):+.1f} deg{w_txt}")

    def _head_zero_calib(self):
        """头部零点标定：把物理头摆正（朝正前）后点此按钮。

        上电时编码器零点可能漂移（本次排障实测：+78°/+94° 偏移而头仍朝正前）。
        流程：先把偏移清零 → 读原始头部读数 → 记为偏移写回 → 桥对所有头部
        读写应用 q−off/q+off。偏移只在本次桥运行内有效（桥启动即清零）。
        """
        if not _state_is_fresh():
            self._set_head_ref_status("读不到桥心跳（桥未运行？），不能标零", "red")
            print("[HEAD ZERO] 未标零：桥心跳缺失。")
            return
        if not _write_head_off(0.0, 0.0):
            self._set_head_ref_status("写偏移 shm 失败", "red")
            return
        time.sleep(0.2)   # 等桥至少一拍：以零偏移输出原始读数
        st = read_arm_shm_state()
        if not st:
            self._set_head_ref_status("读不到真机状态（桥未运行？），不能标零", "red")
            print("[HEAD ZERO] 未标零：读不到真机状态。")
            return
        p = float(st["head_pitch_joint"])
        y = float(st["head_yaw_joint"])
        if not _write_head_off(p, y):
            self._set_head_ref_status("写偏移 shm 失败", "red")
            return
        time.sleep(0.2)   # 等桥应用新偏移
        # 标定后物理头即 0：同步滑块与目标，避免同步回路短暂乱跳
        self._programmatic = True
        try:
            for name in ("head_pitch_joint", "head_yaw_joint"):
                if name in self.slider_vars:
                    self.slider_vars[name].set(0.0)
                self.targets[name] = 0.0
                self._slider_base[name] = 0.0
        finally:
            self._programmatic = False
        self._set_head_ref_status(
            f"头部零点已记录 p_off={math.degrees(p):+.1f}° y_off={math.degrees(y):+.1f}°",
            "green")
        print(f"[HEAD ZERO] 已记头部零点偏移 pitch={p:.4f} yaw={y:.4f} rad "
              f"({math.degrees(p):+.1f}°/{math.degrees(y):+.1f}°)")

    def _on_grip_change(self, side: str, value: str):
        if self._programmatic:
            return
        grip = float(value)
        if side == "left":
            self.grip_left_label_var.set(f"L:{int(grip * 100)}%")
            if abs(self._last_grip_left) < 1e-6 and grip > 1e-6:
                self._anchor_grip_base(LEFT_CURL_JOINTS)
            self._last_grip_left = grip
            self._apply_grip(grip, LEFT_CURL_JOINTS)
        else:
            self.grip_right_label_var.set(f"R:{int(grip * 100)}%")
            if abs(self._last_grip_right) < 1e-6 and grip > 1e-6:
                self._anchor_grip_base(RIGHT_CURL_JOINTS)
            self._last_grip_right = grip
            self._apply_grip(grip, RIGHT_CURL_JOINTS)
        self._schedule_hw_full_sync()

    def _anchor_grip_base(self, joint_list):
        for name in joint_list:
            if name in self.slider_vars:
                self._slider_base[name] = self.slider_vars[name].get()

    def _apply_grip(self, grip: float, joint_list):
        self._grip_updating = True
        try:
            for name in joint_list:
                if name not in self.slider_vars:
                    continue
                base_name = name.split("left_", 1)[-1] if "left_" in name else \
                            name.split("right_", 1)[-1]
                hw = HAND_HW_LIMITS_DEG.get(base_name)
                if hw:
                    lo, hi = math.radians(hw[0]), math.radians(hw[1])
                else:
                    lo, hi = self.limits.get(name, (0.0, 1.5708))
                base = self._slider_base.get(name, 0.0)
                tightened = max(lo, min(hi, base + (hi - base) * grip))
                self._programmatic = True
                self.slider_vars[name].set(tightened)
                self._programmatic = False
                self.targets[name] = tightened
        finally:
            self._grip_updating = False


    _POUR_SKIP_THUMB = True


    _LEFT_PRE_GRASP_DEG: dict[str, float] = {
        "index_pip": 35, "index_mcp": 30,
        "middle_pip": 35, "middle_mcp": 30,
        "ring_pip": 35, "ring_mcp": 30,
        "little_pip": 30, "little_mcp": 25,
        "ff_mcp_aa": 0,
    }
    _LEFT_CLOSE_DEG: dict[str, float] = {
        "index_pip": 47, "index_mcp": 42,
        "middle_pip": 47, "middle_mcp": 42,
        "ring_pip": 47, "ring_mcp": 42,
        "little_pip": 42, "little_mcp": 37,
        "ff_mcp_aa": 0,
    }

    _LEFT_X_PRESET_DEG: dict[str, float] = {
        "thumb_mcp": 5, "thumb_tmc_fe": 5, "thumb_tmc_aa": 75, "thumb_tmc_ps": 10,
        "index_pip": 15, "index_mcp": 10, "ff_mcp_aa": 0,
        "middle_pip": 15, "middle_mcp": 10,
        "ring_pip": 0, "ring_mcp": 0,
        "little_pip": 0, "little_mcp": 0,
    }
    _LEFT_X_TORQUE: dict[str, int] = {
        "index_pip": 25, "index_mcp": 15,
        "middle_pip": 25, "middle_mcp": 15,
    }
    _LEFT_X_WATCH_TIMEOUT_MS: int = 4000
    _LEFT_X_GRIP_HOLD_MS: int = 800
    _LEFT_X_OPEN_DEG: dict[str, float] = {
        "index_pip": 0, "index_mcp": 0, "ff_mcp_aa": 0,
        "middle_pip": 0, "middle_mcp": 0,
        "ring_pip": 0, "ring_mcp": 0,
        "little_pip": 0, "little_mcp": 0,
        "thumb_mcp": 5, "thumb_tmc_fe": 8, "thumb_tmc_aa": 55, "thumb_tmc_ps": 8,
    }

    def _do_custom_grasp(self, side: str,
                         object_name: str = "mineral_water_bottle_500ml",
                         hold_time_s: float = 99999) -> bool:

        hand = self._hw_mgr.get_raw_hand(side)
        if hand is None:
            print(f"[CUSTOM] {side} hand not connected")
            return False

        is_left = (side == "left")

        if is_left:

            print(f"[CUSTOM] {side} 左手固定闭合...")
            open_cmd = {k: math.radians(0) for k in self._LEFT_PRE_GRASP_DEG}
            if not self._hw_mgr.send_joint_targets(side, open_cmd, speed=80, torque=80):
                print(f"[CUSTOM] 张开失败 → {self._hand_status_summary(side)}")
            time.sleep(1.5)
            print(f"[CUSTOM] {side} 四指闭合到位姿...")
            close_cmd = {k: math.radians(v) for k, v in self._LEFT_CLOSE_DEG.items()}
            if not self._hw_mgr.send_joint_targets(side, close_cmd, speed=50, torque=60):
                print(f"[CUSTOM] 闭合失败 → {self._hand_status_summary(side)}")
            time.sleep(1.5)
            print(f"[CUSTOM] {side} ✓ 左手抓取完成（固定闭合，跳过力检测）")
            if hold_time_s < 60:
                time.sleep(hold_time_s)
                ok_release = self._hw_mgr.send_joint_targets(side, open_cmd, speed=80, torque=80)
                print(f"[CUSTOM] {side} 已释放" if ok_release
                      else f"[CUSTOM] 释放失败 → {self._hand_status_summary(side)}")
            return True


        print(f"[CUSTOM] {side} 右手自适应抓取...")
        r = self._hw_mgr.adaptive_grasp(
            side, object_name=object_name,
            hold_time_s=hold_time_s,
            keep_holding=(hold_time_s > 60),
            skip_thumb=self._POUR_SKIP_THUMB,
        )
        ok = r.get("ok", False) if isinstance(r, dict) else False
        print(f"[CUSTOM] {side} 右手抓取: {'✓' if ok else '✗'}")
        return ok


    def _sync_sliders_from_shm(self):

        state = read_arm_shm_state()
        if state:
            for name, rad in state.items():
                if name in self.slider_vars:
                    self.slider_vars[name].set(rad)
                    self.targets[name] = rad
                    self._slider_base[name] = rad

    def _apply_preset(self, arm_preset: str | None,
                      left_hand_preset: str | None,
                      right_hand_preset: str | None):
        self._programmatic = True
        try:
            if arm_preset:
                for name, val in self.config.get("arm_poses", {}).get(arm_preset, {}).items():
                    if name in self.slider_vars:
                        self.slider_vars[name].set(val)
                        self.targets[name] = val
                        self._slider_base[name] = val
            hand_poses = self.config.get("hand_poses", {})
            if left_hand_preset and left_hand_preset in hand_poses:
                for full_name, val in hand_poses[left_hand_preset].items():
                    if not full_name.startswith("left_"):
                        continue
                    if full_name in self.slider_vars:
                        self.slider_vars[full_name].set(val)
                        self.targets[full_name] = val
                        self._slider_base[full_name] = val
            if right_hand_preset and right_hand_preset in hand_poses:
                for full_name, val in hand_poses[right_hand_preset].items():
                    if not full_name.startswith("right_"):
                        continue
                    if full_name in self.slider_vars:
                        self.slider_vars[full_name].set(val)
                        self.targets[full_name] = val
                        self._slider_base[full_name] = val
            self.grip_left_var.set(0.0)
            self.grip_right_var.set(0.0)
        finally:
            self._programmatic = False

        if self.arm_sync_enabled and arm_preset:
            if _arm_targets_valid:
                for name, rad in self.targets.items():
                    if name in R1_SDK_JOINT_NAMES:
                        idx = _R1_SHM_JOINT_IDX.get(name, -1)
                        if idx >= 0:
                            _shm_targets[idx] = max(-3.8, min(3.8, float(rad)))
                _flush_shm()
            else:
                print("[GUI] preset 未下发：同步目标无效（桥未运行或状态全零）")
        self._schedule_hw_full_sync()


    def _on_arm_sync_toggle(self):
        global _arm_targets_valid
        self.arm_sync_enabled = self.arm_sync_var.get()
        if self.arm_sync_enabled:
            self.arm_sync_label.config(text="开", foreground="red")


            real_q = read_arm_shm_state()
            fresh = _state_is_fresh()
            # 三重校验：读到数据 + 非全零 + 数据新鲜（桥还在 2kHz 写心跳）。
            # 任意一条不满足就禁止下发目标——否则 _shm_targets 里的零/旧值
            # 会在下一次 flush 时整体下发，桥会以最高 ~8rad/s 把手臂甩向零位。
            if (real_q
                    and not all(abs(v) < 1e-6 for v in real_q.values())
                    and fresh):

                # 腰恢复目标：优先持久化原点(含腰)，否则用本次同步捕获的真机腰
                if self._saved_home_waist is None:
                    self._pico_original_waist_yaw = float(real_q.get("waist_yaw_joint", 0.0))
                self._pico_waist_synced = True
                self._programmatic = True
                try:
                    snapped = 0
                    for name, rad in real_q.items():
                        idx = _R1_SHM_JOINT_IDX.get(name, -1)
                        if name in self.slider_vars and name in R1_SDK_JOINT_NAMES:
                            self.slider_vars[name].set(rad)
                            self.targets[name] = rad
                            self._slider_base[name] = rad
                            snapped += 1
                        if idx >= 0 and idx < 13:
                            _shm_targets[idx] = rad
                    if snapped > 0:
                        print(f"[GUI] arm sync ON — snapped {snapped} sliders to real robot positions")
                finally:
                    self._programmatic = False
                _arm_targets_valid = True
                # 重置心跳跟踪：下一次心跳中断才再次作废目标。
                self._heartbeat_died = False
                self._seq_stale_ticks = 0
                self._last_state_seq = None   # 下一拍首读即判心跳存活
                # 目标=当前位姿，桥不会动；但主动对齐一次计数器和目标向量，
                # 防止之后任意 flush（滑块/预设/回参考位）携带旧的零目标。
                _flush_shm(mode=1)
            else:
                _arm_targets_valid = False
                if real_q is None:
                    reason = "读不到状态共享内存（桥未运行？）"
                    short = "开⚠ 桥未运行"
                elif all(abs(v) < 1e-6 for v in real_q.values()):
                    reason = "机器人状态全零（未上电或 DDS 无数据）"
                    short = "开⚠ 状态全零"
                else:
                    reason = "状态内存超时（桥 2kHz 心跳缺失）"
                    short = "开⚠ 心跳缺失"
                # 失败原因直接写在勾选框旁：之前只标「开⚠」+ 控制台打印，
                # 用户盯着滑块看不到任何提示，误以为是"头部关节没同步"。
                self.arm_sync_label.config(text=short, foreground="orange")
                print(f"[GUI] arm sync ON — ERROR: 同步失败：{reason}"
                      "已禁止下发目标，避免机器人甩动。")
                self.pico_status_var.set(f"同步失败：{reason}")

            self._start_arm_sync_timer()
        else:
            self.arm_sync_label.config(text="关", foreground="gray")
            self._stop_arm_sync_timer()
            self._heartbeat_died = False
            write_arm_shm_off()

    def _start_arm_sync_timer(self):

        if not hasattr(self, '_arm_sync_timer_running'):
            self._arm_sync_timer_running = False
        if not self._arm_sync_timer_running:
            self._arm_sync_timer_running = True
            self._arm_sync_timer_loop()

    def _stop_arm_sync_timer(self):
        self._arm_sync_timer_running = False

    def _arm_sync_timer_loop(self):
        global _arm_targets_valid

        if self.arm_sync_enabled and self._arm_sync_timer_running:

            # 持续跟随：桥活着（seq 每拍自增）就把未在拖动的滑块对齐真机。
            # 以前只在勾选瞬间吸一次，桥死后再点同步，滑块停在旧值
            # （如 head_yaw=1.66），用户以为"头部关节没同步"。
            seq = _read_state_seq()
            heartbeat_alive = seq is not None and seq != self._last_state_seq
            if heartbeat_alive:
                self._last_state_seq = seq
                self._seq_stale_ticks = 0
                st = read_arm_shm_state()
                if st and not all(abs(v) < 1e-6 for v in st.values()):
                    self._had_state_heartbeat = True
                    self._programmatic = True
                    try:
                        for name, rad in st.items():
                            if name in self.slider_vars and name not in self._dragging:
                                self.slider_vars[name].set(rad)
                    finally:
                        self._programmatic = False
                    if not _arm_targets_valid:
                        self.arm_sync_label.config(text="开⚠ 桥已恢复，重新勾选同步",
                                                    foreground="orange")
                    elif self.arm_sync_label.cget("text") != "开":
                        self.arm_sync_label.config(text="开", foreground="red")
            else:
                self._seq_stale_ticks += 1
                # 心跳一断就作废同步目标并下发 off（防桥重启后 memset 命令 shm
                # 再把 GUI 周期重发的旧目标捡起来 → 猛冲）；只在见过真实心跳后
                # 动作，桥从没跑过时保留勾选瞬间的"桥未运行/状态全零"提示。
                if (self._had_state_heartbeat and _arm_targets_valid
                        and not self._heartbeat_died):
                    self._heartbeat_died = True
                    _arm_targets_valid = False
                    write_arm_shm_off()
                    self.arm_sync_label.config(text="开⚠ 心跳中断，已停发目标",
                                                foreground="orange")
                    print("[GUI] 桥心跳中断 — 已作废同步目标并下发 off，"
                          "重新勾选同步后恢复。")
                elif (self._seq_stale_ticks == 50 and self._had_state_heartbeat):
                    self.arm_sync_label.config(text="开⚠ 心跳缺失", foreground="orange")

            # 周期重发最后一个拖动关节的目标——仅限心跳连续存活期间。
            # 桥死期间写 shm 无意义；且桥重启会 memset 命令 shm，此时
            # 继续写旧目标会给新桥一个瞬变目标 → 甩动。
            if not self._pico_enabled and _arm_targets_valid and heartbeat_alive:
                name = self._last_dragged_arm_joint
                if name and name in self.targets:
                    write_arm_shm(name, self.targets[name])
            self.root.after(20, self._arm_sync_timer_loop)

    def _ensure_hw_mgr(self) -> bool:

        if not HAS_GHAND_SDK:
            print("[HW] GHand SDK 不可用 (缺少 ghand 包)")
            return False
        if self._hw_mgr is not None and self._hw_mgr.adapter == self._hw_adapter:
            return True
        if self._hw_mgr is not None:
            try:
                self._hw_mgr.close_all()
            except Exception as e:
                print(f"[HW] close_all failed: {_describe_exc(e)}")
        try:
            self._hw_mgr = HandHardwareManager(
                adapter=self._hw_adapter, slave_offset=self._hw_slave_offset)
        except Exception as e:
            self._hw_mgr = None
            print(f"[HW] Failed to init hardware manager: {_describe_exc(e)}")
            return False
        self._hw_enabled["left"] = False
        self._hw_enabled["right"] = False
        print(f"[HW] 硬件管理器就绪: adapter={self._hw_adapter} "
              f"slave_offset={self._hw_slave_offset}")
        return True

    def _on_adapter_change(self, _event=None):

        adapter = (self.hw_adapter_var.get() or "").split()[0].strip()
        if not adapter:
            return
        try:
            offset = int(self.hw_slave_offset_var.get())
        except (TypeError, ValueError):
            offset = 0
        self._hw_adapter = adapter
        self._hw_slave_offset = offset
        _save_hw_config(adapter, offset)

        for side in ("left", "right"):
            if self._hw_enabled.get(side) and self._hw_mgr is not None:
                try:
                    self._hw_mgr.disconnect(side)
                except Exception:
                    pass
            self._hw_enabled[side] = False
            self._hw_pending[side] = False
        if hasattr(self, "hw_left_var"):
            self.hw_left_var.set(False)
            self.hw_left_label.config(text="关", foreground="gray")
            self.hw_right_var.set(False)
            self.hw_right_label.config(text="关", foreground="gray")
        self._ensure_hw_mgr()
        print(f"[HW] 网卡已切换 → {self._hw_adapter} "
              f"(slave_offset={self._hw_slave_offset})，请重新勾选同步左手/右手")

    def _refresh_adapter_list(self):

        if not hasattr(self, "hw_adapter_combo"):
            return
        ifaces = _list_ethernet_ifaces()
        display = [f"{name} (UP)" if up else name for name, up in ifaces]
        self.hw_adapter_combo["values"] = display
        print(f"[HW] 已刷新网卡列表: {display or '(无以太网口)'}")

    def _scan_bus(self):

        if not HAS_GHAND_SDK:
            print("[HW] GHand SDK 不可用，无法扫描")
            return
        adapter = (self.hw_adapter_var.get() or "").split()[0].strip()
        if not adapter:
            print("[HW] 未选择网卡，无法扫描")
            return
        if self._hw_mgr is not None and any(self._hw_enabled.values()):
            print("[HW] 请先取消勾选同步左手/右手（断开连接）再扫描")
            return
        print(f"[HW] 正在扫描网卡 {adapter} 的 EtherCAT 从站 ...")
        try:
            result = HandHardwareManager.scan_bus(adapter)
        except Exception as e:
            print(f"[HW] 扫描失败: {e}")
            return
        if not result.get("ok"):
            print(f"[HW] 扫描失败: {result.get('error')}")
            return
        slaves = result.get("slaves", [])
        hands = result.get("hand_indices", [])
        # 用最新总线结果刷新连接用的从站索引缓存：第二只手晚于 GUI 启动才上电
        # 时，旧缓存会一直认为只有 1 只手，导致勾选两侧时左右互抢。
        if self._hw_mgr is not None:
            self._hw_mgr.set_detected_hand_indices(list(hands))
            print(f"[HW] 已刷新从站索引缓存: {hands or '空'}")
        if not slaves:
            print(f"[HW] 网卡 {adapter} 上未发现 EtherCAT 从站（检查网线/供电/分支器）")
            return
        for s in slaves:
            mark = "  ← 手" if s["index"] in hands else ""
            print(f"[HW]   从站[{s['index']}] name={s['name'] or '?'} "
                  f"man=0x{s['man']:x} product=0x{s['product']:x} "
                  f"input={s['input_size']}B output={s['output_size']}B "
                  f"state={s['state']}{mark}")
        if hands:
            offset = result.get("suggested_offset", 0)
            self.hw_slave_offset_var.set(str(offset))
            self._hw_slave_offset = offset
            _save_hw_config(self._hw_adapter, offset)
            print(f"[HW] 检测到 {len(hands)} 只手: 从站 {hands}"
                  f"；分支偏移已自动设为 {offset}"
                  + ("（手接在分支器后，第一只手之前的从站数）" if offset else ""))
            print("[HW] 连接时会自动按手识别从站，可勾选同步左手/右手。")
        else:
            _sizes = "/".join(str(s) for s in CONFIG.hardware.tpdo_sizes)
            print(f"[HW] 未检测到 GHand5 手 (input 应为 {_sizes} 字节)。"
                  "手卡在 INIT 或分支器报错时，请断手部 24V 供电 10 秒后重新上电、"
                  "重插网线再试。")

    def _on_hw_hand_toggle(self, side: str):

        if not self._ensure_hw_mgr():
            print("[HW] Hardware manager not available")
            if side == "left":
                self.hw_left_var.set(False)
            else:
                self.hw_right_var.set(False)
            return

        if side == "left":
            enabled = self.hw_left_var.get()
            label = self.hw_left_label
        else:
            enabled = self.hw_right_var.get()
            label = self.hw_right_label

        if enabled:
            try:


                other_side = "left" if side == "right" else "right"

                indices = getattr(self._hw_mgr, "_detected_hand_indices", None) or []
                if self._hw_enabled.get(other_side) and len(indices) == 1:
                    # 总线上只有一只手：另一侧再勾选只会去抢同一个从站，
                    # 触发「右手需要做主 → 断开左手 → 自动重连失败」的左右互抢
                    # 循环。这里直接拒绝、保持已连接的一侧不动，并给出排查步骤。
                    print(
                        f"[HW] 总线上只检测到 1 只手（从站 {indices[0]}，已被 "
                        f"{other_side} 侧使用），无法同时连接两只手。若确认第二只"
                        f"手已上电：先取消勾选当前侧 → 点「扫描」刷新 → 再同时"
                        f"勾选两侧；扫描仍只有 1 只手时，检查第二只手的 24V 供电/"
                        f"网线/分支器口。")
                    if side == "left":
                        self.hw_left_var.set(False)
                    else:
                        self.hw_right_var.set(False)
                    label.config(text="关", foreground="gray")
                    return

                if side == "left" and self._hw_enabled.get("right"):

                    pass
                elif side == "right" and self._hw_enabled.get("left"):

                    print(f"[HW] 右手需要做主，先断开左手...")
                    self._hw_mgr.disconnect("left")
                    self._hw_enabled["left"] = False
                    self.hw_left_var.set(False)
                    self.hw_left_label.config(text="关", foreground="black")

                ok = self._hw_mgr.connect(side)
                if ok:
                    self._hw_enabled[side] = True
                    label.config(text="开", foreground="red")
                    print(f"[HW] {side} hand connected")


                    if side == "right" and other_side == "left":
                        try:
                            if self._hw_mgr.connect("left"):
                                self._hw_enabled["left"] = True
                                self.hw_left_var.set(True)
                                self.hw_left_label.config(text="开", foreground="red")
                                print("[HW] left hand reconnected (shared master)")
                        except Exception:
                            pass

                    self._start_hw_flush()
                else:
                    raise RuntimeError("Connection failed")
            except Exception as e:
                print(f"[HW] {side} hand connect error: {_describe_exc(e)}")
                print(f"[HW] {self._hand_status_summary(side)}")
                if side == "left":
                    self.hw_left_var.set(False)
                else:
                    self.hw_right_var.set(False)
                label.config(text="失败", foreground="orange")
                self._hw_enabled[side] = False
        else:
            self._hw_mgr.disconnect(side)
            self._hw_enabled[side] = False
            self._hw_pending[side] = False
            label.config(text="关", foreground="gray")
            print(f"[HW] {side} hand disconnected")

    def _schedule_hw_publish(self, name: str):

        if name.startswith("left_") and self._hw_enabled.get("left"):
            self._hw_pending["left"] = True
            self._maybe_flush_hw("left")
        elif name.startswith("right_") and self._hw_enabled.get("right"):
            self._hw_pending["right"] = True
            self._maybe_flush_hw("right")

    def _schedule_hw_full_sync(self):

        if self._hw_enabled.get("left"):
            self._hw_pending["left"] = True
            self._maybe_flush_hw("left")
        if self._hw_enabled.get("right"):
            self._hw_pending["right"] = True
            self._maybe_flush_hw("right")

    def _maybe_flush_hw(self, side: str):

        now = time.monotonic()
        if now - self._hw_last_send[side] >= self._hw_min_interval:
            self._publish_hw_targets(side)

    def _publish_hw_targets(self, side: str):

        if self._hw_mgr is None or not self._hw_enabled.get(side, False):
            return

        now = time.monotonic()
        if now - self._hw_last_send[side] < self._hw_min_interval:
            return


        prefix = f"{side}_"
        targets_rad = {}
        for base_name in JOINT_BASE_TO_GHAND_ID:
            full_name = prefix + base_name
            rad = self.targets.get(full_name)
            if rad is not None:
                targets_rad[base_name] = rad

        if not targets_rad:
            return


        for key in ("little_pip", "little_mcp", "lf_pip", "lf_mcp"):
            if key in targets_rad:
                print(f"[HW DEBUG] {side} {key} → {targets_rad[key]:.4f} rad ({math.degrees(targets_rad[key]):.1f}°)")

        ok = self._hw_mgr.send_joint_targets(side, targets_rad)
        if not ok:
            print(f"[HW] 发送关节目标失败 → {self._hand_status_summary(side)}")
            self._hw_enabled[side] = False
            if side == "left":
                self.hw_left_var.set(False)
                self.hw_left_label.config(text="断", foreground="red")
            else:
                self.hw_right_var.set(False)
                self.hw_right_label.config(text="断", foreground="red")
            return

        self._hw_last_send[side] = now
        self._hw_pending[side] = False

    def _start_hw_flush(self):

        if not hasattr(self, '_hw_flush_running'):
            self._hw_flush_running = False
        if not self._hw_flush_running:
            self._hw_flush_running = True
            self._flush_hw_loop()

    def _flush_hw_loop(self):

        if any(self._hw_enabled.values()):
            for side in ("left", "right"):
                if self._hw_pending.get(side) and self._hw_enabled.get(side):
                    self._maybe_flush_hw(side)
            self._hw_flush_running = True
            self.root.after(33, self._flush_hw_loop)
        else:
            self._hw_flush_running = False


    def _on_adaptive_grasp(self, side: str):

        from threading import Thread

        if self._hw_mgr is None:
            self._ag_status_label.config(text="硬件未就绪", foreground="orange")
            return

        obj = self._ag_obj_var.get()
        try:
            hold_s = float(self._ag_hold_var.get())
        except ValueError:
            hold_s = 5.0


        if side == "both":
            sides = []
            if self._hw_enabled.get("left"):
                sides.append("left")
            if self._hw_enabled.get("right"):
                sides.append("right")
            if not sides:
                self._ag_status_label.config(text="未连接任何手", foreground="orange")
                return
        else:
            if not self._hw_enabled.get(side):
                self._ag_status_label.config(text=f"{side}手未连接", foreground="orange")
                return
            sides = [side]


        for s in sides:
            if s in self._ag_running:
                self._ag_status_label.config(text=f"{s}手抓取中...", foreground="blue")
                return


        self._hw_flush_running = False
        for s in sides:
            self._hw_pending[s] = False

        for s in sides:
            self._ag_running.add(s)
        self._ag_status_label.config(text=f"抓取中: {','.join(sides)}...", foreground="blue")
        self._ag_btn_left.config(state="disabled")
        self._ag_btn_right.config(state="disabled")
        self._ag_btn_both.config(state="disabled")


        _queue = list(sides)
        _results: dict[str, dict] = {}

        def _run_next():
            if not _queue:

                self._on_ag_done(
                    sides,
                    {s: _results[s] for s in sides}
                )
                return
            s = _queue.pop(0)

            ok = self._do_custom_grasp(s, object_name=obj, hold_time_s=hold_s)
            r = {"ok": ok, "state": "done" if ok else "empty_grasp"}
            _results[s] = r
            self.root.after(10, _run_next)

        self.root.after(10, _run_next)

    def _on_ag_done(self, sides: list[str], results: dict):

        for s in sides:
            self._ag_running.discard(s)
        self._ag_btn_left.config(state="normal")
        self._ag_btn_right.config(state="normal")
        self._ag_btn_both.config(state="normal")


        if any(self._hw_enabled.values()):
            self._start_hw_flush()

        ok = all(r["ok"] for r in results.values())
        states = ", ".join(f"{s}:{r['state']}" for s, r in results.items())
        if ok:
            self._ag_status_label.config(text=f"✓ {states}", foreground="green")
        else:
            errs = "; ".join(str(r.get("error", "")) for r in results.values() if not r["ok"])
            self._ag_status_label.config(text=f"✗ {errs or states}", foreground="red")


    def _setup_signal_handlers(self):

        for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
            try:
                signal.signal(sig, self._on_signal)
            except (ValueError, OSError):
                pass

    def _on_signal(self, signum, frame):

        sig_name = signal.Signals(signum).name
        print(f"\n[HW] Received {sig_name}, shutting down...")
        try:
            self._on_close()
        except Exception:
            pass
        os._exit(0)


    def _pico_self_check(self):

        if self._pico_selfcheck_running:
            return
        ip = self.pico_target_ip_var.get().strip() or PICO_TARGET_IP_DEFAULT
        self._pico_selfcheck_running = True
        self.pico_selfcheck_btn.config(state=tk.DISABLED, text="自检中...")
        self.pico_selfcheck_status_var.set(f"正在 ping {ip} ...")
        self.pico_selfcheck_label.config(foreground="gray")

        def worker() -> None:
            try:

                if _ping_ip(ip):
                    self._pico_self_check_done(
                        ip, True, f"✓ 已连通 {ip}，可直接启动PICO桥遥操")
                    return

                reachable = None
                for iface in _list_up_ipv4_ifaces():
                    if _ping_ip(ip, iface=iface):
                        reachable = iface
                        break
                if reachable is None:
                    self._pico_self_check_done(
                        ip, False,
                        f"✗ {ip} 所有网卡都不通 — 检查PICO开机/连同一WiFi后重点自检")
                    return

                print(f"[PICO自检] {ip} 经网卡 {reachable} 可达, 尝试添加主机路由...")
                added = self._pico_add_host_route(ip, reachable)
                if added and _ping_ip(ip):
                    self._pico_self_check_done(
                        ip, True,
                        f"✓ 已修复路由(经{reachable})并连通 {ip} — 可启动遥操")
                elif added:
                    self._pico_self_check_done(
                        ip, False,
                        f"✗ 已加路由(经{reachable})但 {ip} 仍不通 — 检查PICO状态")
                else:
                    self._pico_self_check_done(
                        ip, False,
                        f"✗ 修复失败(需密码) — 终端执行: sudo ip route add {ip}/32 dev {reachable}")
            except Exception as e:
                self._pico_self_check_done(ip, False, f"✗ 自检异常: {e}")

        threading.Thread(target=worker, daemon=True).start()

    def _pico_self_check_done(self, ip: str, ok: bool, msg: str) -> None:

        def _apply() -> None:
            self._pico_selfcheck_running = False
            self.pico_selfcheck_btn.config(state=tk.NORMAL, text="🔍 遥操连接自检")
            self.pico_selfcheck_status_var.set(msg)
            self.pico_selfcheck_label.config(
                foreground="#1a7f37" if ok else "#c62828")
            print(f"[PICO自检] {ip}: {msg}")
            if not ok:
                try:
                    self.root.bell()
                except Exception:
                    pass
        self.root.after(0, _apply)

    def _pico_add_host_route(self, ip: str, iface: str) -> bool:

        route = f"{ip}/32"
        try:
            out = subprocess.run(["ip", "route", "show", ip],
                                 capture_output=True, text=True, timeout=5).stdout
            if out.split() and out.split()[0] == ip:
                return True
        except Exception:
            pass
        fixer = "/usr/local/bin/pico_route_fix.sh"
        for cmd in (["sudo", "-n", fixer, ip, iface],
                    ["sudo", "-n", "ip", "route", "add", route, "dev", iface],
                    ["pkexec", "ip", "route", "add", route, "dev", iface]):
            if cmd[0] == "sudo" and cmd[2] == fixer and not Path(fixer).is_file():
                continue
            try:
                r = subprocess.run(cmd, capture_output=True, text=True, timeout=90)
                if r.returncode == 0 or "exists" in (r.stderr or ""):
                    return True
            except Exception as e:
                print(f"[PICO自检] 路由添加失败({cmd[0]}): {e}")
        return False

    def _pico_toggle_bridge(self):

        if self._pico_bridge_proc is not None:
            self._pico_stop_bridge()
            return

        ip = self.pico_ip_var.get().strip() or PICO_PC_IP_DEFAULT
        act = self.pico_act_var.get()

        launcher = str(CONFIG.paths.package.run_pico_dual_bridge_sh)
        if not Path(launcher).is_file():
            self.pico_bridge_status_var.set("错误: 脚本不存在")
            print(f"[PICO] ERROR: Launcher not found: {launcher}")
            return

        env = os.environ.copy()
        env["PICO_PC_IP"] = ip


        result = subprocess.run(
            ["ip", "-4", "-br", "addr", "show"], capture_output=True, text=True)
        if ip not in result.stdout:
            print(f"[PICO] WARNING: IP {ip} not found on any interface!")
            print(f"[PICO] Available IPs:\n{result.stdout}")

        print(f"[PICO] Starting bridge: {launcher} IP={ip} activation={act}")
        self.pico_bridge_btn.config(text="⏹ 停止PICO桥", state=tk.DISABLED)
        self.pico_bridge_status_var.set("启动中...")
        self._pico_bridge_err_lines: list[str] = []

        try:
            self._pico_bridge_proc = subprocess.Popen(
                ["/bin/bash", launcher, "--activation", act],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                env=env, text=True, bufsize=1)
            self.pico_bridge_btn.config(state=tk.NORMAL, text="⏹ 停止PICO桥")
            self.pico_bridge_status_var.set("运行中(等待Pico连接...)")

            t = threading.Thread(target=self._pico_read_bridge_output, daemon=True)
            t.start()

            self.root.after(3000, self._pico_check_bridge_health)
            print("[PICO] Bridge process started")
        except Exception as e:
            print(f"[PICO] Bridge start failed: {e}")
            self._pico_bridge_proc = None
            self.pico_bridge_btn.config(state=tk.NORMAL, text="▶ 启动PICO桥")
            self.pico_bridge_status_var.set(f"启动失败: {e}")

    def _pico_check_bridge_health(self):

        if self._pico_bridge_proc is None:
            return
        ret = self._pico_bridge_proc.poll()
        if ret is not None:

            err_text = "\n".join(getattr(self, '_pico_bridge_err_lines', [])[-5:])
            print(f"[PICO] Bridge DIED with exit code {ret}")
            if err_text:
                print(f"[PICO] Last output:\n{err_text}")
            self._pico_bridge_proc = None
            self.pico_bridge_btn.config(state=tk.NORMAL, text="▶ 启动PICO桥")
            self.pico_bridge_status_var.set(f"桥接异常退出(码{ret})")
            try:
                self.root.bell()
            except Exception:
                pass

    def _pico_read_bridge_output(self):

        if self._pico_bridge_proc is None:
            return
        try:
            for line in self._pico_bridge_proc.stdout:
                line = line.rstrip()
                print(f"[PICO BRIDGE] {line}")

                err_lines = getattr(self, '_pico_bridge_err_lines', [])
                err_lines.append(line)
                if len(err_lines) > 20:
                    err_lines.pop(0)
                self._pico_bridge_err_lines = err_lines
        except Exception:
            pass


        if self._pico_bridge_proc is not None:
            ret = self._pico_bridge_proc.poll()
            if ret is not None and ret != 0:
                print(f"[PICO] Bridge exited with code {ret}")

    def _pico_stop_bridge(self):

        if self._pico_bridge_proc is None:
            return


        if self._pico_enabled:
            self._pico_stop_teleop()

        proc = self._pico_bridge_proc
        self._pico_bridge_proc = None
        try:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=2)
            print("[PICO] Bridge stopped")
        except Exception as e:
            print(f"[PICO] Bridge stop error: {e}")

        self.pico_bridge_btn.config(text="▶ 启动PICO桥")
        self.pico_bridge_status_var.set("已停止")

    def _pico_start_teleop(self):

        if self._pico_enabled or self._pico_stopping:
            return


        if _HAS_IK and self._pico_ik is None:
            self.pico_status_var.set("初始化IK...")
            self.root.update()
            try:
                self._pico_ik = PicoR1DualArmIK()
                print("[PICO] IK solver ready (CasADi+IPOPT)")
            except Exception as e:
                print(f"[PICO] IK init failed: {e}")
                self.pico_status_var.set(f"IK错误: {e}")
                return

        if not self.arm_sync_enabled:
            print("[PICO] Enabling arm sync for Pico teleop...")
            self.arm_sync_var.set(True)
            self._on_arm_sync_toggle()

        if not _arm_targets_valid:
            print("[PICO] ERROR: 桥未运行或状态无效，无法启动遥操作（已阻止下发，避免甩动）。")
            self.pico_status_var.set("无法启动：桥未运行/状态无效")
            self.arm_sync_var.set(False)
            self._on_arm_sync_toggle()
            return


        if not self._pico_paused:
            state = read_arm_shm_state()
            if state:
                current_waist = float(state.get("waist_yaw_joint", 0.0))
            else:
                current_waist = float(_shm_targets[12]) if len(_shm_targets) > 12 else 0.0

            self._pico_waist_yaw = current_waist
            self._rbtn_a_prev = False
            self._rbtn_b_prev = False
            self._pico_original_q = list(self._home_q) if self._home_q is not None else list(_FIXED_HOME_Q[:10])

            print(f"[PICO] 回原点目标(home): L={[round(v,2) for v in self._pico_original_q[:5]]} "
                  f"R={[round(v,2) for v in self._pico_original_q[5:]]} "
                  f"waist={self._pico_original_waist_yaw:.2f}")

        self._pico_enabled = True
        self._pico_stopping = False
        self._pico_paused = False

        self.pico_btn_start.config(state=tk.DISABLED)
        self.pico_btn_stop.config(state=tk.NORMAL)
        self.pico_btn_pause.config(state=tk.NORMAL)
        self.pico_btn_restart.config(state=tk.DISABLED)

        self.pico_status_var.set("遥操中 ●")
        print("[PICO] Teleop enabled")
        self._pico_teleop_tick()

    def _pico_stop_teleop(self):

        if self._pico_stopping or (not self._pico_enabled and not self._pico_paused):
            return

        self._pico_stopping = True
        self._pico_enabled = False
        self._pico_paused = False

        self.pico_btn_start.config(state=tk.DISABLED)
        self.pico_btn_stop.config(state=tk.DISABLED)
        self.pico_btn_pause.config(state=tk.DISABLED)
        self.pico_btn_restart.config(state=tk.DISABLED)


        self._pico_ctrl._deactivate("left")
        self._pico_ctrl._deactivate("right")
        if self._pico_ik is not None:
            self._pico_ik._deactivate("left")
            self._pico_ik._deactivate("right")


        _request_pico_hold_both()
        self._pico_both_reset()

        target_q = self._pico_original_q if self._pico_original_q is not None else [0.0] * 10
        start_q_state = read_arm_shm_state()
        if start_q_state:
            start_q = [start_q_state.get(n, 0.0) for n in R1_SDK_JOINT_NAMES[:10]]
        else:
            start_q = list(_shm_targets[:10])

        # 腰恢复目标优先级：持久化原点(含腰) > 成功同步过的真机腰 > 不驱动腰(保持当前)。
        # 绝不能用 0.0 默认值：同步未成功时曾把躯干误转 ~91°。
        if self._saved_home_waist is not None:
            self._pico_original_waist_yaw = float(self._saved_home_waist)
            self._pico_waist_restore = True
        else:
            self._pico_waist_restore = self._pico_waist_synced
        waist_desc = (f"restore→{self._pico_original_waist_yaw:.2f}"
                      if self._pico_waist_restore else "hold")
        print(f"[PICO] Returning to origin: L={[round(v,2) for v in target_q[:5]]} "
              f"R={[round(v,2) for v in target_q[5:]]} waist={waist_desc}")
        self.pico_status_var.set("回原点中...")
        self._pico_return_tick(target_q, start_q, 0)

    def _pico_restart_teleop(self):

        if self._pico_enabled:
            return
        self._pico_ik = None
        print("[PICO] Restarting teleop...")
        self._pico_start_teleop()

    def _pico_pause_teleop(self):

        if not self._pico_enabled or self._pico_stopping:
            return

        self._pico_enabled = False
        self._pico_stopping = False
        self._pico_paused = True


        self._pico_ctrl._deactivate("left")
        self._pico_ctrl._deactivate("right")
        if self._pico_ik is not None:
            self._pico_ik._deactivate("left")
            self._pico_ik._deactivate("right")


        _request_pico_hold_both()
        self._pico_both_reset()


        _flush_shm(mode=1)

        self.pico_btn_start.config(state=tk.NORMAL)
        self.pico_btn_stop.config(state=tk.NORMAL)
        self.pico_btn_pause.config(state=tk.DISABLED)
        self.pico_btn_restart.config(state=tk.NORMAL)
        self.pico_status_var.set("已暂停 ⏸")
        self._set_side_led("left", "off")
        self._set_side_led("right", "off")
        print("[PICO] Teleop paused — holding current joints")

    def _pico_both_reset(self):

        self._pico_both_mode = False
        self.pico_btn_both.config(
            text=f"🤝 双臂同时解锁 ({PICO_BOTH_ARM_DELAY:.0f}s后生效)")
        self.pico_both_status_var.set("")

    def _pico_both_toggle(self):

        self._pico_both_mode = not self._pico_both_mode
        if self._pico_both_mode:
            _request_pico_arm_both()
            self.pico_btn_both.config(text="🤝 双臂同时锁定")
            self.pico_both_status_var.set(
                f"双臂 {PICO_BOTH_ARM_DELAY:.0f}s 后激活...")
            print("[PICO] Both-arm arming requested")
        else:
            _request_pico_hold_both()
            self._pico_both_reset()
            self.pico_both_status_var.set("双臂已锁定")
            print("[PICO] Both-arm hold requested")


    def _pico_return_tick(self, target_q: list[float], start_q: list[float], steps: int):

        max_steps = 60
        if steps >= max_steps:

            for i in range(min(10, len(target_q))):
                if i < len(_shm_targets):
                    _shm_targets[i] = float(target_q[i])

            # 腰只在有效性标志为真时才写入目标（否则保持遥操结束时的当前腰位）
            if self._pico_waist_restore and len(_shm_targets) > 12:
                _shm_targets[12] = self._pico_original_waist_yaw
                self.targets["waist_yaw_joint"] = self._pico_original_waist_yaw
            if self._pico_waist_restore:
                self._pico_waist_yaw = self._pico_original_waist_yaw

            self._programmatic = True
            try:
                for i, name in enumerate(R1_SDK_JOINT_NAMES[:10]):
                    if i < len(_shm_targets):
                        self.targets[name] = float(_shm_targets[i])
                        if name in self.slider_vars:
                            self.slider_vars[name].set(float(_shm_targets[i]))
            finally:
                self._programmatic = False
            _flush_shm(mode=1)
            self._pico_stopping = False
            self._pico_ik = None
            self.pico_status_var.set("已回原点 ✓")
            self._set_side_led("left", "off")
            self._set_side_led("right", "off")
            self.pico_btn_start.config(state=tk.NORMAL)
            self.pico_btn_stop.config(state=tk.DISABLED)
            self.pico_btn_pause.config(state=tk.DISABLED)
            self.pico_btn_restart.config(state=tk.NORMAL)
            print("[PICO] Return to origin complete, teleop stopped")
            return


        t = (steps + 1) / max_steps
        alpha = t * t * (3 - 2 * t)
        for i in range(min(10, len(target_q))):
            if i < len(_shm_targets):
                _shm_targets[i] = start_q[i] + (target_q[i] - start_q[i]) * alpha

        # 腰只在有效性标志为真时才参与插值（否则保持当前腰位不动）
        if self._pico_waist_restore and len(_shm_targets) > 12:
            _shm_targets[12] = self._pico_waist_yaw + (self._pico_original_waist_yaw - self._pico_waist_yaw) * alpha
            self.targets["waist_yaw_joint"] = _shm_targets[12]

        _flush_shm(mode=1)


        self._programmatic = True
        try:
            for i, name in enumerate(R1_SDK_JOINT_NAMES[:10]):
                if i < len(_shm_targets):
                    self.targets[name] = float(_shm_targets[i])
                    if name in self.slider_vars:
                        self.slider_vars[name].set(float(_shm_targets[i]))
        finally:
            self._programmatic = False

        self.pico_status_var.set(f"回原点中... {int(alpha*100)}%")
        self.root.after(33, lambda: self._pico_return_tick(target_q, start_q, steps + 1))


    def _load_home_file(self):
        """启动时读回持久化的原点（🏠 设置原点时保存，含腰 yaw）。

        GUI 重启后无需重新同步/设置，返回原点仍回自定义位姿。
        """
        try:
            if not HOME_Q_FILE.exists():
                print("[HOME] 无持久化原点文件，使用默认位姿")
                return
            data = json.loads(HOME_Q_FILE.read_text(encoding="utf-8"))
            arm_q = data.get("arm_q")
            waist = data.get("waist_yaw")
            if not (isinstance(arm_q, list) and len(arm_q) == 10
                    and all(isinstance(v, (int, float)) for v in arm_q)):
                print(f"[HOME] 原点文件 arm_q 格式不对，忽略: {HOME_Q_FILE}")
                return
            self._home_q = [float(v) for v in arm_q]
            self._pico_original_q = list(self._home_q)
            if isinstance(waist, (int, float)):
                self._saved_home_waist = float(waist)
            waist_str = (f"{self._saved_home_waist:.2f}"
                         if self._saved_home_waist is not None else "无")
            print(f"[HOME] 已加载持久化原点: L={[round(v,2) for v in self._home_q[:5]]} "
                  f"R={[round(v,2) for v in self._home_q[5:]]} waist={waist_str}")
        except Exception as e:
            print(f"[HOME] 读取原点文件失败（忽略）: {e}")

    def _set_home(self):

        state = read_arm_shm_state()
        if not state:
            print("[HOME] 读不到机器人状态，无法设置原点（bridge 未运行？）")
            self.pico_status_var.set("设置原点失败：读不到状态")
            return
        if not _state_is_fresh():
            print("[HOME] 状态内存超时，无法设置原点（桥 2kHz 心跳缺失）")
            self.pico_status_var.set("设置原点失败：状态超时")
            return
        self._home_q = [state.get(n, 0.0) for n in R1_SDK_JOINT_NAMES[:10]]
        self._pico_original_q = list(self._home_q)
        self._saved_home_waist = float(state.get("waist_yaw_joint", 0.0))
        try:
            HOME_Q_FILE.parent.mkdir(parents=True, exist_ok=True)
            HOME_Q_FILE.write_text(
                json.dumps(
                    {"arm_q": [round(v, 6) for v in self._home_q],
                     "waist_yaw": round(self._saved_home_waist, 6)},
                    ensure_ascii=False, indent=2),
                encoding="utf-8")
        except Exception as e:
            print(f"[HOME] 原点文件写入失败: {e}")
        print(f"[HOME] 原点已设为当前位姿: L={[round(v,2) for v in self._home_q[:5]]} "
              f"R={[round(v,2) for v in self._home_q[5:]]} "
              f"waist={self._saved_home_waist:.2f}")
        self.pico_status_var.set("原点已设置 ✓（已持久化，含腰）")

    def _go_home(self):

        if self._pico_stopping:
            return


        if self._pico_enabled:
            if self._home_q is not None:
                self._pico_original_q = list(self._home_q)
            self._pico_stop_teleop()
            return


        if self._home_q is None:
            self._home_q = list(_FIXED_HOME_Q[:10])

        self._pico_original_q = list(self._home_q)
        target_q = list(self._home_q)

        state = read_arm_shm_state()
        if state:
            start_q = [state.get(n, 0.0) for n in R1_SDK_JOINT_NAMES[:10]]
            self._pico_waist_yaw = float(state.get("waist_yaw_joint", 0.0))
            # 腰目标优先级：持久化原点(含腰) > 成功同步过的真机腰 > 不驱动腰(保持当前)。
            # 绝不能用 0.0 默认值：同步未成功时曾把躯干误转 ~91°。
            if self._saved_home_waist is not None:
                self._pico_original_waist_yaw = float(self._saved_home_waist)
                self._pico_waist_restore = True
            else:
                self._pico_waist_restore = self._pico_waist_synced
        else:
            start_q = list(_shm_targets[:10])
            self._pico_waist_restore = False   # 状态不可用：本次回原点不驱动腰

        waist_desc = (f"restore→{self._pico_original_waist_yaw:.2f}"
                      if self._pico_waist_restore else "hold")
        print(f"[HOME] 返回原点: L={[round(v,2) for v in target_q[:5]]} "
              f"R={[round(v,2) for v in target_q[5:]]} waist={waist_desc}")
        self._pico_stopping = True
        self._pico_enabled = False
        self.pico_status_var.set("回原点中...")
        self._pico_return_tick(target_q, start_q, 0)


    def _pico_kill_teleop_procs(self):

        import subprocess as sp
        killed = []


        try:
            result = sp.run(["pgrep", "-f", "r1_arm_json_bridge"],
                          capture_output=True, text=True, timeout=5)
            pids = result.stdout.strip().split()
            for pid in pids:
                if not pid:
                    continue
                try:
                    sp.run(["kill", pid], timeout=2)
                    killed.append(f"r1_arm_json_bridge({pid})")
                except Exception:
                    pass
        except Exception:
            pass

        if killed:
            print(f"[PICO] Killed: {', '.join(killed)}")
        else:
            print("[PICO] No teleop processes to kill")

    def _pico_teleop_tick(self):

        if not self._pico_enabled or self._pico_stopping:
            return


        state = read_arm_shm_state()
        if state:
            current_joints = [state.get(n, 0.0) for n in R1_SDK_JOINT_NAMES[:10]]
        else:
            current_joints = list(_shm_targets[:10])


        result = {"left": None, "right": None}
        waist_modified = False

        if _HAS_IK:

            if self._pico_ik is None:
                print("[PICO] Initializing IK solver (CasADi+IPOPT)...")
                self._pico_ik = PicoR1DualArmIK()
                print("[PICO] IK solver ready.")

            pico_state = self._pico_ctrl.read_state()

            if pico_state is not None:


                a_btn = pico_state.get("right", {}).get("a_button", False)
                b_btn = pico_state.get("right", {}).get("b_button", False)
                step = 0.0
                if a_btn and not self._rbtn_a_prev:
                    step = self._pico_waist_step
                elif b_btn and not self._rbtn_b_prev:
                    step = -self._pico_waist_step
                self._rbtn_a_prev = a_btn
                self._rbtn_b_prev = b_btn
                if step != 0.0:
                    self._pico_waist_yaw += step
                    self._pico_waist_yaw = max(-1.92, min(1.92, self._pico_waist_yaw))
                    if len(_shm_targets) > 12:
                        _shm_targets[12] = self._pico_waist_yaw
                        self.targets["waist_yaw_joint"] = self._pico_waist_yaw
                    waist_modified = True

                ik_result = self._pico_ik.update(current_joints, pico_state)
                result = ik_result
        else:

            result = self._pico_ctrl.update(current_joints)

        modified = False
        if result["left"] is not None:
            for i, idx in enumerate(PicoTeleopController.LEFT_JOINT_IDX):
                if idx < len(_shm_targets):
                    _shm_targets[idx] = result["left"][i]
            modified = True
        if result["right"] is not None:
            for i, idx in enumerate(PicoTeleopController.RIGHT_JOINT_IDX):
                if idx < len(_shm_targets):
                    _shm_targets[idx] = result["right"][i]
            modified = True


        _now = time.time()
        if not hasattr(self, "_pico_dbg_last") or _now - self._pico_dbg_last >= 1.0:
            self._pico_dbg_last = _now
            _ps = locals().get("pico_state")
            _lc = (_ps or {}).get("left", {}) if _ps else {}
            _rc = (_ps or {}).get("right", {}) if _ps else {}
            _lp = _lc.get("position") or [0.0, 0.0, 0.0]
            _lcur = current_joints[1] if len(current_joints) > 1 else float("nan")
            _rcur = current_joints[6] if len(current_joints) > 6 else float("nan")
            _lik = result["left"][1] if result.get("left") is not None else float("nan")
            _rik = result["right"][1] if result.get("right") is not None else float("nan")


            _la = (self._pico_ik._left_anchor_pico_pos if (self._pico_ik is not None
                    and self._pico_ik._left_anchor_pico_pos is not None) else None)
            _dp = ([_lp[0] - _la[0], _lp[1] - _la[1], _lp[2] - _la[2]] if _la else None)
            _dps = (f" dPico=[{_dp[0]:+.2f},{_dp[1]:+.2f},{_dp[2]:+.2f}]" if _dp else " dPico=?")
            print(f"[PICO-DBG] L act={_lc.get('active')} trk={_lc.get('tracking_valid')} "
                  f"pos=[{_lp[0]:+.2f},{_lp[1]:+.2f},{_lp[2]:+.2f}]{_dps} "
                  f"roll {_lcur:+.3f}->{_lik:+.3f} | "
                  f"R act={_rc.get('active')} trk={_rc.get('tracking_valid')} "
                  f"roll {_rcur:+.3f}->{_rik:+.3f}", flush=True)

        if modified or waist_modified:

            for i, name in enumerate(R1_SDK_JOINT_NAMES[:10]):
                if i < len(_shm_targets):
                    self.targets[name] = float(_shm_targets[i])

            _flush_shm(mode=1)


        self._programmatic = True
        try:
            self._sync_sliders_from_shm()
        finally:
            self._programmatic = False


        self._pico_update_status(result)


        self._pico_timer_id = self.root.after(33, self._pico_teleop_tick)

    def _pico_update_status(self, result: dict):

        state = self._pico_ctrl.read_state()
        for side in ("left", "right"):
            if state is None:
                self._set_side_led(side, "red")
                continue
            ctrl = state.get(side, {})
            tracking = bool(ctrl.get("tracking_valid", False))
            active = bool(ctrl.get("active", False))
            if active:
                self._set_side_led(side, "active")
            elif tracking:
                self._set_side_led(side, "green")
            else:
                self._set_side_led(side, "red")


        if self._pico_recording:
            self.pico_rec_status_var.set(f"● {self._pico_rec_frames}帧")

    def _set_side_led(self, side: str, state: str) -> None:

        colors = {
            "off":    "#666666",
            "red":    "#e53935",
            "green":  "#43a047",
            "active": "#f9a825",
        }
        label = getattr(self, "_pico_led", {}).get(side)
        if label is not None:
            label.config(foreground=colors.get(state, "#666666"))

    def _pico_idle_poll(self):

        if not self._pico_enabled:
            state = self._pico_ctrl.read_state()
            if self._pico_paused:

                self.pico_status_var.set("已暂停 ⏸")
                if state is None:
                    self._set_side_led("left", "red")
                    self._set_side_led("right", "red")
                else:
                    left = state.get("left", {})
                    right = state.get("right", {})
                    self._set_side_led(
                        "left", "green" if left.get("tracking_valid") else "red")
                    self._set_side_led(
                        "right", "green" if right.get("tracking_valid") else "red")
            elif state is None:
                self.pico_status_var.set("未连接")
                self._set_side_led("left", "red")
                self._set_side_led("right", "red")
            else:
                left = state.get("left", {})
                right = state.get("right", {})
                left_ok = left.get("tracking_valid", False)
                right_ok = right.get("tracking_valid", False)
                bridge_ok = state.get("pico_bridge_running", False)
                if left_ok or right_ok:
                    self.pico_status_var.set("已连接")
                elif bridge_ok:
                    self.pico_status_var.set("搜索中...")
                else:
                    self.pico_status_var.set("未连接")
                self._set_side_led(
                    "left", "active" if left.get("active")
                    else ("green" if left_ok else "red")
                )
                self._set_side_led(
                    "right", "active" if right.get("active")
                    else ("green" if right_ok else "red")
                )
        self.root.after(500, self._pico_idle_poll)

    def _pico_handle_long_press(self, pico_state) -> bool:

        trig = pico_state.get("right", {}).get("trigger", 0.0)
        pressed = trig > 0.5
        now = time.time()

        if pressed and not self._lp_trigger_held:

            self._lp_trigger_held = True
            self._lp_trigger_since = now
            self._lp_trigger_fired = False
        elif pressed and self._lp_trigger_held and not self._lp_trigger_fired:
            if now - self._lp_trigger_since >= self._lp_trigger_hold_sec:
                self._lp_trigger_fired = True
                if self._pico_enabled:
                    print("[PICO] Long-press trigger → pause")
                    self._pico_pause_teleop()
                elif self._pico_paused:
                    print("[PICO] Long-press trigger → resume")
                    self._pico_start_teleop()
                return True
        elif not pressed and self._lp_trigger_held:

            self._lp_trigger_held = False
            self._lp_trigger_since = None
            self._lp_trigger_fired = False
        return False

    def _pico_handle_left_trigger(self, pico_state) -> bool:

        trig = pico_state.get("left", {}).get("trigger", 0.0)
        pressed = trig > 0.5
        now = time.time()

        if pressed and not self._lp_rec_trigger_held:

            self._lp_rec_trigger_held = True
            self._lp_rec_trigger_since = now
            self._lp_rec_trigger_fired = False
        elif pressed and self._lp_rec_trigger_held and not self._lp_rec_trigger_fired:
            if now - self._lp_rec_trigger_since >= self._lp_trigger_hold_sec:
                self._lp_rec_trigger_fired = True
                print("[PICO] 左手 trigger 长按 → 结束录制")
                self._pico_stop_recording()
                return True
        elif not pressed and self._lp_rec_trigger_held:

            self._lp_rec_trigger_held = False
            self._lp_rec_trigger_since = None
            if not self._lp_rec_trigger_fired:
                self._pico_click_recording()
            self._lp_rec_trigger_fired = False
        return False

    def _pico_click_recording(self):

        if not self._pico_recording:
            self._pico_start_recording()
            return
        self._pico_rec_paused = not self._pico_rec_paused
        if self._pico_rec_paused:
            self.pico_rec_btn.config(text="⏸ 已暂停")
            self.pico_rec_status_var.set(f"⏸ 已暂停 {self._pico_rec_frames}帧")
            print("[PICO REC] 暂停录制")
        else:
            self.pico_rec_btn.config(text="■ 停止录制")
            self.pico_rec_status_var.set(f"● {self._pico_rec_frames}帧")
            print("[PICO REC] 恢复录制")

    def _pico_handle_left_xy(self, pico_state):

        left = pico_state.get("left", {})
        x_pressed = bool(left.get("x_button", left.get("a_button", False)))
        y_pressed = bool(left.get("y_button", left.get("b_button", False)))

        if x_pressed != self._lbtn_x_prev or y_pressed != self._lbtn_y_prev:
            print(f"[PICO DEBUG] 左手按键变化 x={x_pressed} y={y_pressed} "
                  f"hw_mgr={self._hw_mgr is not None} hw_enabled_right={self._hw_enabled.get('right')}")

        if x_pressed and not self._lbtn_x_prev:
            self._left_grasp_start()
        if y_pressed and not self._lbtn_y_prev:
            self._left_grasp_open()

        self._lbtn_x_prev = x_pressed
        self._lbtn_y_prev = y_pressed

    def _left_grasp_start(self):

        if self._hw_mgr is None or not self._hw_enabled.get("right"):
            print(f"[PICO] 左手 X 按下，但右手灵巧手未连接 "
                  f"(hw_mgr={self._hw_mgr is not None}, enabled={self._hw_enabled.get('right')})")
            return
        self._glove_suppress_right = True
        self._hw_pending["right"] = False
        if self._left_grasp_after_id is not None:
            self.root.after_cancel(self._left_grasp_after_id)
            self._left_grasp_after_id = None
        if self._left_watch_after_id is not None:
            self.root.after_cancel(self._left_watch_after_id)
            self._left_watch_after_id = None
        ok = self._hw_mgr.send_joint_targets(
            "right",
            {k: math.radians(v) for k, v in self._LEFT_X_PRESET_DEG.items()},
            speed=60, torque=100,
        )
        print(f"[PICO] 左手 X → 预设角度 (send={ok})"
              + ("" if ok else f" → {self._hand_status_summary('right')}"))
        self._left_grasp_after_id = self.root.after(350, self._left_grasp_torque)

    def _left_grasp_open(self):

        if self._left_grasp_after_id is not None:
            self.root.after_cancel(self._left_grasp_after_id)
            self._left_grasp_after_id = None
        if self._left_watch_after_id is not None:
            self.root.after_cancel(self._left_watch_after_id)
            self._left_watch_after_id = None
        if self._hw_mgr is None or not self._hw_enabled.get("right"):
            print(f"[PICO] 左手 Y 按下，但右手灵巧手未连接 "
                  f"(hw_mgr={self._hw_mgr is not None}, enabled={self._hw_enabled.get('right')})")
            self._glove_suppress_right = False
            return
        self._hw_pending["right"] = False
        ok = self._hw_mgr.send_joint_targets(
            "right",
            {k: math.radians(v) for k, v in self._LEFT_X_OPEN_DEG.items()},
            speed=60, torque=100,
        )
        self._glove_suppress_right = False
        print(f"[PICO] 左手 Y → 张开 (send={ok})"
              + ("" if ok else f" → {self._hand_status_summary('right')}"))

    def _left_grasp_torque(self):

        self._left_grasp_after_id = None
        if self._hw_mgr is None or not self._hw_enabled.get("right"):
            return
        self._hw_pending["right"] = False
        ok = self._hw_mgr.send_joint_torque("right", self._LEFT_X_TORQUE)
        print(f"[PICO] 左手 X → 力矩抓取 (send={ok})"
              + ("" if ok else f" → {self._hand_status_summary('right')}"))

        self._left_watch_started = time.monotonic()
        self._left_watch_last_sum = None
        self._left_watch_stable = 0
        if self._left_watch_after_id is not None:
            self.root.after_cancel(self._left_watch_after_id)
        self._left_watch_after_id = self.root.after(50, self._left_watch_limit)

    def _left_watch_limit(self):

        self._left_watch_after_id = None
        if self._hw_mgr is None or not self._hw_enabled.get("right"):
            self._glove_suppress_right = False
            return

        if time.monotonic() - self._left_watch_started > self._LEFT_X_WATCH_TIMEOUT_MS / 1000.0:
            print("[PICO] 左手 X → 抓取检测超时，强制释放")
            self._left_auto_release()
            return
        angles = self._hw_mgr.get_joint_angles_deg("right")
        if not angles:
            self._left_watch_after_id = self.root.after(50, self._left_watch_limit)
            return
        pip_bases = ("index_pip", "middle_pip")
        ratios: list[float] = []
        cur_sum = 0.0
        n = 0
        for base in pip_bases:
            ang = angles.get(base)
            limit = JOINT_HW_LIMITS_DEG.get(base)
            if ang is None or limit is None or limit[1] <= 0:
                continue
            ratios.append(ang / limit[1])
            cur_sum += ang
            n += 1

        if ratios and min(ratios) >= 0.95:
            print(f"[PICO] 左手 X → 空抓到软限位 (食指/中指 PIP 最慢 {min(ratios):.0%})，"
                  f"保持 {self._LEFT_X_GRIP_HOLD_MS}ms 后释放")
            self._left_watch_after_id = self.root.after(
                self._LEFT_X_GRIP_HOLD_MS, self._left_auto_release)
            return

        if n > 0 and self._left_watch_last_sum is not None:
            if abs(cur_sum - self._left_watch_last_sum) < 2.0:
                self._left_watch_stable += 1
            else:
                self._left_watch_stable = 0
        self._left_watch_last_sum = cur_sum
        if self._left_watch_stable >= 6:
            print("[PICO] 左手 X → 抓到物体，力矩保持夹持（按 Y 松开）")
            return
        self._left_watch_after_id = self.root.after(50, self._left_watch_limit)

    def _left_auto_release(self):

        if self._left_watch_after_id is not None:
            self.root.after_cancel(self._left_watch_after_id)
            self._left_watch_after_id = None
        print("[PICO] 左手 X → 自动释放")
        self._left_grasp_open()

    def _pico_gesture_tick(self):

        pico_state = self._pico_ctrl.read_state()
        if pico_state is not None:
            self._pico_handle_long_press(pico_state)
            self._pico_handle_left_trigger(pico_state)
            self._pico_handle_left_xy(pico_state)
        self.root.after(100, self._pico_gesture_tick)

    def _pico_on_sensitivity(self, value: str):

        s = float(value)
        self.pico_sens_label_var.set(f"{s:.1f}x")

        if _HAS_IK and self._pico_ik is not None:
            self._pico_ik.pos_gain = s
            self._pico_ik.rot_gain = s * 0.33
        else:
            self._pico_ctrl.gain_pos = s
            self._pico_ctrl.gain_rot = s * 0.33


    def _pico_toggle_recording(self):

        if self._pico_recording:
            self._pico_stop_recording()
        else:
            self._pico_start_recording()

    def _pico_start_recording(self):

        ts = time.strftime("%Y%m%d_%H%M%S")
        RECORDINGS_DIR.mkdir(parents=True, exist_ok=True)
        self._pico_rec_file = RECORDINGS_DIR / f"pico_rec_{ts}.jsonl"

        try:
            self._pico_rec_fh = open(self._pico_rec_file, "w", encoding="utf-8")
            header = {
                "version": 2,
                "mode": "r1ghand_teleop",
                "rate_hz": 30,
                "arm_joint_names": R1_ARM_JOINTS,
                "hand_joint_names": HAND_JOINT_NAMES,
                "start_ts": time.time(),
            }
            self._pico_rec_fh.write(json.dumps(header, ensure_ascii=False) + "\n")
            self._pico_rec_fh.flush()
            self._pico_recording = True
            self._pico_rec_frames = 0
            self._pico_rec_paused = False
            self.pico_rec_btn.config(text="■ 停止录制")
            self.pico_rec_status_var.set("● 0帧")
            print(f"[PICO REC] Recording → {self._pico_rec_file}")
            self._pico_record_tick()
        except Exception as e:
            print(f"[PICO REC] Failed to start: {e}")
            self._pico_rec_fh = None
            self._pico_rec_file = None

    def _pico_stop_recording(self):

        if not self._pico_recording:
            return
        self._pico_recording = False
        self._pico_rec_paused = False
        if self._pico_rec_timer_id is not None:
            self.root.after_cancel(self._pico_rec_timer_id)
            self._pico_rec_timer_id = None
        if self._pico_rec_fh:
            footer = {"end_ts": time.time(), "frame_count": self._pico_rec_frames}
            self._pico_rec_fh.write(json.dumps(footer, ensure_ascii=False) + "\n")
            self._pico_rec_fh.close()
            self._pico_rec_fh = None
        self.pico_rec_btn.config(text="● 录制")
        self.pico_rec_status_var.set(f"已保存 {self._pico_rec_frames}帧")
        if self._pico_rec_file and self._pico_rec_file.exists():
            self._pico_play_file = str(self._pico_rec_file)
            self.pico_play_btn.config(state=tk.NORMAL)
        print(f"[PICO REC] Saved {self._pico_rec_frames} frames → {self._pico_rec_file}")

    def _pico_record_tick(self):

        if not self._pico_recording or self._pico_rec_fh is None:
            self._pico_rec_timer_id = None
            return

        if self._pico_rec_paused:

            self._pico_rec_timer_id = self.root.after(33, self._pico_record_tick)
            return

        try:

            fb = read_arm_shm_state()
            if fb:
                arm = [fb.get(n, 0.0) for n in R1_ARM_JOINTS]
            else:
                arm = [float(_shm_targets[i]) if i < len(_shm_targets) else 0.0
                       for i in range(len(R1_ARM_JOINTS))]


            hand: list[float] = []
            for side, side_joints in (("left", LEFT_HAND_JOINTS),
                                      ("right", RIGHT_HAND_JOINTS)):
                fb_rad: dict[str, float] | None = None
                if self._hw_mgr is not None:
                    try:
                        fb_rad = self._hw_mgr.get_joint_angles_rad(side)
                    except Exception:
                        fb_rad = None
                for full_name in side_joints:
                    base = full_name.split("_", 1)[1]
                    if fb_rad is not None:
                        hand.append(fb_rad.get(base, self.targets.get(full_name, 0.0)))
                    else:
                        hand.append(self.targets.get(full_name, 0.0))

            frame = {"ts": time.time(), "arm": arm, "hand": hand}
            self._pico_rec_fh.write(json.dumps(frame, ensure_ascii=False) + "\n")
            self._pico_rec_fh.flush()
            self._pico_rec_frames += 1
        except Exception:
            pass

        self._pico_rec_timer_id = self.root.after(33, self._pico_record_tick)


    def _pico_browse_recording(self):

        from tkinter import filedialog
        path = filedialog.askopenfilename(
            initialdir=str(RECORDINGS_DIR),
            title="选择录制文件",
            filetypes=[("JSONL files", "*.jsonl"), ("JSON files", "*.json"), ("All", "*")])
        if path:
            self._pico_play_file = path
            self.pico_play_btn.config(state=tk.NORMAL)
            self.pico_play_status_var.set(f"已选择: {Path(path).name}")
            print(f"[PICO PLAY] Selected: {path}")

    def _pico_start_playback(self):

        if self._pico_playing:
            return

        rec_path = getattr(self, '_pico_play_file', None)
        if not rec_path:
            from tkinter import filedialog
            rec_path = filedialog.askopenfilename(
                initialdir=str(RECORDINGS_DIR),
                title="选择录制文件",
                filetypes=[("JSONL files", "*.jsonl"), ("JSON files", "*.json"), ("All", "*")])
            if not rec_path:
                return
            self._pico_play_file = rec_path

        if not Path(rec_path).exists():
            print(f"[PICO PLAY] File not found: {rec_path}")
            return

        try:
            self._pico_play_load(rec_path)
        except Exception as e:
            print(f"[PICO PLAY] Load error: {e}")
            return


        if self._pico_enabled:
            print("[PICO PLAY] Pausing teleop before playback")
            self._pico_pause_teleop()

        if not self.arm_sync_enabled:
            print("[PICO PLAY] Enabling arm sync...")
            self.arm_sync_var.set(True)
            self._on_arm_sync_toggle()

        if not _arm_targets_valid:
            print("[PICO PLAY] ERROR: 桥未运行或状态无效，无法回放（已阻止下发，避免甩动）。")
            self.pico_play_status_var.set("无法回放：桥未运行/状态无效")
            return

        self._pico_play_speed = self.pico_play_speed_var.get()
        self._pico_playing = True
        self._pico_play_index = 0
        self.pico_play_btn.config(state=tk.DISABLED)
        self.pico_play_stop_btn.config(state=tk.NORMAL)
        self.pico_play_status_var.set("回放中 ▶")
        print(f"[PICO PLAY] Playing {len(self._pico_play_frames)} frames at {self._pico_play_speed}x")
        self._pico_playback_tick()

    def _pico_play_load(self, path: str):

        frames = []
        hand_frames = []
        with open(path, "r", encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    obj = json.loads(line)
                    if "arm" in obj:
                        frames.append(obj["arm"])
                        hand_frames.append(obj.get("hand"))
                except json.JSONDecodeError:
                    continue
        if not frames:
            raise ValueError("No arm data in recording")
        self._pico_play_frames = frames
        self._pico_play_hand_frames = hand_frames
        has_hand = any(h is not None for h in hand_frames)
        print(f"[PICO PLAY] Loaded {len(frames)} frames "
              f"({'with hand joints' if has_hand else 'arm only'})")

    def _pico_playback_tick(self):

        if not self._pico_playing:
            return

        total = len(self._pico_play_frames)
        if self._pico_play_index >= total:
            if self._pico_play_looping:
                self._pico_play_index = 0
                print("[PICO PLAY] Looping...")
            else:
                self._pico_stop_playback()
                return

        frame = self._pico_play_frames[self._pico_play_index]
        hand = (self._pico_play_hand_frames[self._pico_play_index]
                if self._pico_play_index < len(self._pico_play_hand_frames) else None)

        mode = self._pico_play_target.get()
        play_arm = mode in ("arm", "both")
        play_hand = mode in ("hand", "both")

        self._programmatic = True
        try:
            if play_arm:
                idx_to_name = {v: k for k, v in _R1_SHM_JOINT_IDX.items()}
                for i, rad in enumerate(frame):
                    if i < len(_shm_targets):
                        _shm_targets[i] = float(rad)
                    name = idx_to_name.get(i)
                    if name and name in self.slider_vars:
                        self.slider_vars[name].set(float(rad))
                        self.targets[name] = float(rad)
                        self._slider_base[name] = float(rad)


            if play_hand and hand:
                for j, name in enumerate(HAND_JOINT_NAMES):
                    if j >= len(hand):
                        break
                    rad = float(hand[j])
                    self.targets[name] = rad
                    if name in self.slider_vars:
                        self.slider_vars[name].set(rad)
                        self._slider_base[name] = rad
        finally:
            self._programmatic = False

        if play_arm:
            _flush_shm(mode=1)

        if play_hand and hand:
            self._schedule_hw_full_sync()
        self._pico_play_index += 1

        progress = self._pico_play_index / total * 100
        self.pico_play_status_var.set(f"回放中 ▶ {self._pico_play_index}/{total}")


        interval = int(33 / max(self._pico_play_speed, 0.1))
        self.root.after(interval, self._pico_playback_tick)

    def _pico_stop_playback(self):

        self._pico_playing = False
        self.pico_play_btn.config(state=tk.NORMAL)
        self.pico_play_stop_btn.config(state=tk.DISABLED)
        self.pico_play_status_var.set("已停止")

        self._sync_sliders_from_shm()
        print("[PICO PLAY] Stopped")


    def _read_glove_state(self) -> dict | None:

        if self._glove_type in (GLOVE_TYPE_MANUS, GLOVE_TYPE_QN):
            return self._read_manus_state()
        try:
            if not GLOVE_STATE_FILE.is_file():
                return None
            data = json.loads(GLOVE_STATE_FILE.read_text(encoding="utf-8"))
            ts = data.get("timestamp", 0.0)
            if time.time() - ts > 1.0:
                return None
            return data
        except Exception:
            return None

    def _read_manus_state(self) -> dict | None:

        with self._manus_udp_lock:
            joints = {"left": dict(self._manus_joints["left"]),
                      "right": dict(self._manus_joints["right"])}
            last = dict(self._manus_last)
        now = time.monotonic()
        state = {"glove_bridge_running": True, "timestamp": time.time()}
        for side in ("left", "right"):
            valid = bool(joints[side]) and (now - last[side]) <= 0.5
            state[side] = {"tracking_valid": valid, "joints": joints[side],
                           "timestamp": last[side], "invalid_reason": ""}
        return state

    def _start_manus_udp(self):

        self._manus_udp_stop.clear()
        try:
            self._viewer_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        except OSError as e:
            print(f"[VIEWER] 转发 socket 创建失败: {e}")
            self._viewer_sock = None
        self._manus_udp_thread = threading.Thread(
            target=self._manus_udp_reader, daemon=True, name="manus-udp-reader")
        self._manus_udp_thread.start()

    def _stop_manus_udp(self):

        self._manus_udp_stop.set()
        t = self._manus_udp_thread
        self._manus_udp_thread = None
        if t is not None and t.is_alive():
            t.join(timeout=1.0)
        with self._manus_udp_lock:
            self._manus_joints = {"left": {}, "right": {}}
            self._manus_last = {"left": 0.0, "right": 0.0}
        if self._viewer_sock is not None:
            try:
                self._viewer_sock.close()
            except OSError:
                pass
            self._viewer_sock = None

    def _start_qn_udp(self):

        # 复用 Manus 链路的转发 socket（懒创建，两条链路不会同时启用）。
        if self._viewer_sock is None:
            try:
                self._viewer_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            except OSError as e:
                print(f"[VIEWER] 转发 socket 创建失败: {e}")
                self._viewer_sock = None
        self._qn_udp_stop.clear()
        self._qn_udp_thread = threading.Thread(
            target=self._qn_udp_reader, daemon=True, name="qn-udp-reader")
        self._qn_udp_thread.start()

    def _stop_qn_udp(self):

        self._qn_udp_stop.set()
        t = self._qn_udp_thread
        self._qn_udp_thread = None
        if t is not None and t.is_alive():
            t.join(timeout=1.0)
        with self._manus_udp_lock:
            self._manus_joints = {"left": {}, "right": {}}
            self._manus_last = {"left": 0.0, "right": 0.0}

    def _manus_udp_reader(self):

        socks = {}
        for side, port in MANUS_UDP_PORTS.items():
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                s.bind(("127.0.0.1", port))
                s.setblocking(False)
                socks[s] = side
            except OSError as e:
                print(f"[GLOVE] Manus UDP 绑定 {port} 失败: {e}")
        if not socks:
            return
        # 每侧 UDP 包到达间隔统计（诊断用）：桥以 60Hz 发送，间隔应稳定在
        # ~16.7ms；抖动大说明该侧手套帧流不规律。
        gap_ms = {"left": [], "right": []}
        last_arr = {"left": None, "right": None}
        last_report = time.monotonic()
        try:
            while not self._manus_udp_stop.is_set():
                if time.monotonic() - last_report >= 10.0:
                    for sd in ("left", "right"):
                        gs = gap_ms[sd]
                        if gs:
                            slow = sum(1 for g in gs if g > 50.0)
                            line = (f"[UDP] {sd}: 包数={len(gs)} "
                                    f"间隔 min={min(gs):.1f}ms max={max(gs):.1f}ms "
                                    f"avg={sum(gs) / len(gs):.1f}ms 超50ms={slow} "
                                    f"转发viewer={self._viewer_fwd[sd]}")
                            print(line, flush=True)
                            _diag(line)
                    gap_ms = {"left": [], "right": []}
                    last_report = time.monotonic()
                try:
                    readable, _, _ = select.select(list(socks.keys()), [], [], 0.05)
                except OSError:
                    readable = []
                if not readable:
                    continue
                for s in readable:
                    side = socks[s]
                    latest = None
                    while True:
                        try:
                            data, _addr = s.recvfrom(2048)
                        except (BlockingIOError, OSError):
                            break
                        if len(data) >= 92 and data[0:4] == b"GHND":
                            latest = data
                    if latest is None:
                        continue
                    self._forward_manus_to_viewer(side, latest)
                    self._maybe_auto_open_viewer(side)
                    vals = struct.unpack_from("<18f", latest, 20)
                    joints = {}
                    for idx, base in MANUS_ACTIVE_JOINTS:
                        v = float(vals[idx])
                        if math.isfinite(v):
                            joints[base] = v
                    with self._manus_udp_lock:
                        self._manus_joints[side] = joints
                        self._manus_last[side] = time.monotonic()
                    now = time.monotonic()
                    if last_arr[side] is not None:
                        gap_ms[side].append((now - last_arr[side]) * 1000.0)
                        if len(gap_ms[side]) > 600:
                            gap_ms[side].pop(0)
                    last_arr[side] = now
        finally:
            for s in socks:
                try:
                    s.close()
                except Exception:
                    pass

    def _qn_build_ghnd(self, seq: int, rads: dict[str, float]) -> bytes:

        # 启能流只有 13 个活动关节：按 MANUS_ACTIVE_JOINTS 填进 GHND 18 槽位
        # （kJointNames 顺序），其余槽位填 0，包格式与 Manus 桥一致（92 字节）。
        vals = [0.0] * 18
        for idx, base in MANUS_ACTIVE_JOINTS:
            v = rads.get(base)
            if v is not None and math.isfinite(v):
                vals[idx] = v
        return (b"GHND" + struct.pack("<HHIQ18f", 1, 18, seq & 0xFFFFFFFF,
                                      time.time_ns() // 1000, *vals))

    def _qn_udp_reader(self):

        # 启能手套直读（GHand-Python-SDK-V2.0.2 教程 08.glove_control.py 的数据
        # 通路，不再启动 05_qn_viewer_teleop 二进制）：一个 UDP socket 收手套
        # 原始流（一帧含左右手），解析映射成 GHand5 关节（弧度）写进
        # _manus_joints/_manus_last，并打包成 GHND 92 字节包转发给模型窗口，
        # 镜像/转发/遥操链路与 Manus 完全共用。
        sock = None
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind((QN_GLOVE_UDP_IP, QN_GLOVE_UDP_PORT))
            sock.setblocking(False)
        except OSError as e:
            print(f"[GLOVE] 启能手套 UDP 绑定 {QN_GLOVE_UDP_IP}:{QN_GLOVE_UDP_PORT} "
                  f"失败: {e}")
            self.root.after(0, self._qn_udp_bind_failed)
            return
        print(f"[GLOVE] 启能手套 UDP 监听 {QN_GLOVE_UDP_IP}:{QN_GLOVE_UDP_PORT}，"
              f"等待手套数据流…")
        # 本机可达 IP 提示：手套侧需把 UDP 流目标设为本机 IP:8080（教程里
        # 192.168.1.19 是教程机器的地址，不是本机）。
        try:
            probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            probe.connect(("10.255.255.255", 1))
            local_ip = probe.getsockname()[0]
            probe.close()
            print(f"[GLOVE] 本机 IP 约为 {local_ip}，请确认启能手套侧的 UDP 目标"
                  f"已设为 {local_ip}:{QN_GLOVE_UDP_PORT}")
        except OSError:
            pass
        gap_ms = {"left": [], "right": []}
        last_arr = {"left": None, "right": None}
        last_report = time.monotonic()
        raw_pkts = 0
        parse_fail = 0
        seen_any = False
        warned_no_data = False
        seq = 0
        try:
            while not self._qn_udp_stop.is_set():
                if time.monotonic() - last_report >= 10.0:
                    if raw_pkts == 0 and not seen_any and not warned_no_data:
                        warned_no_data = True
                        line = ("[QN] 10 秒内未收到任何 UDP 数据：请确认手套已开机，"
                                "且手套侧已把数据流目标设为本机 IP:8080"
                                "（见上方 [GLOVE] 本机 IP 提示）")
                        print(line, flush=True)
                        _diag(line)
                    elif raw_pkts:
                        line = (f"[QN] 本周期原始包={raw_pkts} 解析失败={parse_fail} "
                                f"有效侧={sum(1 for g in gap_ms.values() if g)}/2")
                        print(line, flush=True)
                        _diag(line)
                    for sd in ("left", "right"):
                        gs = gap_ms[sd]
                        if gs:
                            slow = sum(1 for g in gs if g > 50.0)
                            line = (f"[QN] {sd}: 包数={len(gs)} "
                                    f"间隔 min={min(gs):.1f}ms max={max(gs):.1f}ms "
                                    f"avg={sum(gs) / len(gs):.1f}ms 超50ms={slow} "
                                    f"转发viewer={self._viewer_fwd[sd]}")
                            print(line, flush=True)
                            _diag(line)
                    gap_ms = {"left": [], "right": []}
                    raw_pkts = 0
                    parse_fail = 0
                    last_report = time.monotonic()
                try:
                    readable, _, _ = select.select([sock], [], [], 0.05)
                except OSError:
                    readable = []
                if not readable:
                    continue
                latest = None
                while True:
                    try:
                        data, _addr = sock.recvfrom(32 * 1024)
                    except (BlockingIOError, OSError):
                        break
                    latest = data
                if latest is None:
                    continue
                raw_pkts += 1
                if not seen_any:
                    seen_any = True
                    print(f"[QN] 收到首个数据包: {len(latest)} 字节 "
                          f"来源={_addr} 开头={latest[:64]!r}", flush=True)
                frames = _qn_parse_glove(latest)
                if not frames:
                    parse_fail += 1
                    continue
                now = time.monotonic()
                with self._manus_udp_lock:
                    for side, rads in frames.items():
                        if not rads:
                            continue
                        self._manus_joints[side] = rads
                        self._manus_last[side] = now
                for side, rads in frames.items():
                    if not rads:
                        continue
                    seq += 1
                    self._forward_manus_to_viewer(side, self._qn_build_ghnd(seq, rads))
                    self._maybe_auto_open_viewer(side)
                    if last_arr[side] is not None:
                        gap_ms[side].append((now - last_arr[side]) * 1000.0)
                        if len(gap_ms[side]) > 600:
                            gap_ms[side].pop(0)
                    last_arr[side] = now
        finally:
            if sock is not None:
                try:
                    sock.close()
                except Exception:
                    pass

    def _forward_manus_to_viewer(self, glove_side: str, packet: bytes):

        # 把 Manus 桥的 GHND 关节包转发给 GHand Native Viewer：桥发给 GUI 的
        # 15000/15001 已被本 GUI 绑定（viewer 绑同样端口会失败导致模型静止），
        # 因此转发到 15002/15003，viewer 用 --port 对应端口启动。
        sock = self._viewer_sock
        if sock is None:
            return
        hand_side = self._glove_map.get(glove_side)
        if hand_side is None:
            return
        if not self._glove_enabled:
            return
        try:
            mirror = bool(self.glove_mirror_var.get()) and (glove_side != hand_side)
        except Exception:
            mirror = False
        if mirror:
            buf = bytearray(packet)
            for idx, base in MANUS_ACTIVE_JOINTS:
                if base in GLOVE_MIRROR_JOINTS:
                    v = struct.unpack_from("<f", buf, 20 + 4 * idx)[0]
                    struct.pack_into("<f", buf, 20 + 4 * idx, -v)
            packet = bytes(buf)
        try:
            sock.sendto(packet, ("127.0.0.1", MANUS_VIEWER_PORTS[hand_side]))
            self._viewer_fwd[hand_side] += 1
        except OSError:
            pass

    def _maybe_auto_open_viewer(self, glove_side: str):

        # 哪个手套真的有数据包，才自动弹它映射的手的模型窗口；每侧每会话最多
        # 一次，手动关掉后不自动重开（用按钮可重开）。
        if not self._glove_enabled:
            return
        hand_side = self._glove_map.get(glove_side)
        if hand_side is None or self._viewer_launched[hand_side]:
            return
        self._viewer_launched[hand_side] = True
        self.root.after(0, self._auto_start_viewer, hand_side)

    def _toggle_hand_viewer(self, side: str):

        side_cn = "左" if side == "left" else "右"
        proc = self._viewer_procs.get(side)
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=3)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
            self._viewer_procs[side] = None
            self._viewer_btn[side].config(text=f"▶ 打开{side_cn}手模型")
            print(f"[VIEWER] 已关闭{side_cn}手模型")
            return
        exe = GHAND_VIEWER_EXE
        urdf = GHAND_VIEWER_URDFS.get(side)
        port = MANUS_VIEWER_PORTS.get(side)
        if not urdf or not port:
            print(f"[VIEWER] 配置缺少 {side} 侧的端口/URDF")
            return
        if not os.path.isfile(exe):
            print(f"[VIEWER] 找不到 ghand_viewer: {exe}（检查 teleop.yaml viewer_exe）")
            return
        if not os.path.isfile(urdf):
            print(f"[VIEWER] 找不到 URDF: {urdf}")
            return
        # 端口被占说明已有一个 viewer 在收该端口（可能是另一个 GUI 或手动开的），
        # 不再开第二个窗口——否则新窗口绑不上端口，模型静止还造成困惑。
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            probe.bind(("127.0.0.1", port))
        except OSError:
            print(f"[VIEWER] 端口 {port} 已被占用（已有 viewer 在收数据），"
                  f"未重复打开{side_cn}手模型")
            return
        finally:
            probe.close()
        try:
            self._viewer_procs[side] = subprocess.Popen(
                [exe, "--urdf", urdf, "--port", str(port)],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                start_new_session=True)
            self._viewer_launched[side] = True
            self._viewer_btn[side].config(text=f"■ 关闭{side_cn}手模型")
            print(f"[VIEWER] 已启动{side_cn}手模型 (port={port})；"
                  f"模型跟随 Manus 手套数据")
        except OSError as e:
            print(f"[VIEWER] 启动{side_cn}手模型失败: {e}")

    def _auto_start_viewer(self, side: str):

        # 仅在进入 Manus 运行态时触发一次：已在运行或端口已被占用（可能手动开过
        # viewer）都不重开，避免用户关掉窗口后又自动弹回来。
        proc = self._viewer_procs.get(side)
        if proc is not None and proc.poll() is None:
            return
        port = MANUS_VIEWER_PORTS[side]
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            probe.bind(("127.0.0.1", port))
        except OSError:
            print(f"[VIEWER] 端口 {port} 已被占用（可能已手动打开 viewer），跳过自动弹出")
            return
        finally:
            probe.close()
        self._toggle_hand_viewer(side)

    def _kill_app_spawned_viewers(self, app_pid: int,
                                  proc_comm: str = "ghand_viewer",
                                  timeout_s: float = 45.0):

        # ghand_teleop 启动后不久会 fork 出自己的 ghand_viewer（绑 15000/15001，
        # 用 config/ 里的 URDF）。本 GUI 已先占用这两个端口收 Manus 数据，它的
        # bind 会失败、窗口必然静止。这里扫描 /proc，把父进程为 app_pid 的
        # viewer 清掉，只保留 GUI 在 15002/15003 开的跟随模型窗口。
        # 实测 ghand_teleop 要等手检测完成后（启动后 ~12s）才 fork viewer，
        # 所以观察窗要给足（45s）；app 进程一消失就提前收工（此时 killpg
        # 已连 viewer 一起清掉）。
        deadline = time.monotonic() + timeout_s
        killed = set()
        while time.monotonic() < deadline:
            try:
                os.kill(app_pid, 0)
            except ProcessLookupError:
                return
            except PermissionError:
                # 看不到状态也当作还活着，继续扫（正常路径 app_pid 是自己的
                # 子进程，不会走到这里）。
                pass
            try:
                entries = os.listdir("/proc")
            except OSError:
                return
            for ent in entries:
                if not ent.isdigit():
                    continue
                pid = int(ent)
                if pid in killed:
                    continue
                try:
                    with open(f"/proc/{pid}/stat", "r", encoding="utf-8") as f:
                        stat = f.read()
                except OSError:
                    continue
                rb = stat.rfind(")")
                comm = stat[stat.find("(") + 1:rb]
                if comm != proc_comm:
                    continue
                try:
                    # "pid (comm) state ppid ..."
                    ppid = int(stat[rb + 2:].split()[1])
                except (IndexError, ValueError):
                    continue
                if ppid != app_pid:
                    continue
                try:
                    os.kill(pid, signal.SIGTERM)
                    killed.add(pid)
                    print(f"[VIEWER] 已清理 ghand_teleop 自带的模型窗口 "
                          f"(pid={pid})，保留 GUI 的跟随模型窗口", flush=True)
                except OSError:
                    pass
            time.sleep(0.5)

    def _on_glove_map_change(self):

        label_to_side = {"左手": "left", "右手": "right", "关": None}
        self._glove_map["left"] = label_to_side.get(self.glove_left_map_var.get())
        self._glove_map["right"] = label_to_side.get(self.glove_right_map_var.get())
        print(f"[GLOVE] 映射: 左手套→{self._glove_map['left']} "
              f"右手套→{self._glove_map['right']}")

    def _set_glove_status(self, text: str, color: str):

        self.glove_status_label.config(text=text, foreground=color)

    def _on_glove_type_change(self):

        new_type = self.glove_type_var.get()
        if new_type == self._glove_type:
            return
        self._stop_glove_pipeline()
        self._glove_type = new_type
        if new_type == GLOVE_TYPE_OFF:
            self._set_glove_status("关", "gray")
            return
        if new_type == GLOVE_TYPE_IO:
            self._start_io_glove()
        elif new_type == GLOVE_TYPE_MANUS:
            self._start_manus_glove()
        elif new_type == GLOVE_TYPE_QN:
            self._start_qn_glove()

    def _terminate_proc_tree(self, proc: subprocess.Popen):

        # SIGINT 整个进程组（Popen 用 start_new_session=True 自成一组），
        # 5 秒不退再 SIGKILL。
        try:
            if proc.poll() is None:
                try:
                    pgid = os.getpgid(proc.pid)
                    own_group = pgid == proc.pid
                except ProcessLookupError:
                    pgid = None
                    own_group = False

                if own_group:
                    os.killpg(pgid, signal.SIGINT)
                else:
                    proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    if own_group:
                        os.killpg(pgid, signal.SIGKILL)
                    else:
                        proc.kill()
                    proc.wait(timeout=2)
        except Exception as e:
            print(f"[GLOVE] stop error: {e}")

    def _stop_glove_pipeline(self):


        self._glove_enabled = False
        if self._glove_timer_id is not None:
            try:
                self.root.after_cancel(self._glove_timer_id)
            except Exception:
                pass
            self._glove_timer_id = None

        self._stop_manus_udp()
        self._stop_qn_udp()


        if self._glove_proc is not None:
            proc = self._glove_proc
            self._glove_proc = None
            self._glove_proc_kind = None
            self._terminate_proc_tree(proc)
            print("[GLOVE] 手套链路已停止")

        # 窗口是 Manus 链路的一部分：链路一停，GUI 自己开的模型窗口也一起关，
        # 并复位自动弹出标记（下次进 Manus 时重新弹出）。
        self._stop_hand_viewers()

    def _stop_hand_viewers(self):

        for side in ("left", "right"):
            side_cn = "左" if side == "left" else "右"
            proc = self._viewer_procs.get(side)
            if proc is not None and proc.poll() is None:
                try:
                    proc.terminate()
                    proc.wait(timeout=3)
                except Exception:
                    try:
                        proc.kill()
                    except Exception:
                        pass
                print(f"[VIEWER] 已关闭{side_cn}手模型窗口", flush=True)
            self._viewer_procs[side] = None
            self._viewer_launched[side] = False
            btn = self._viewer_btn.get(side)
            if btn is not None:
                btn.config(text=f"▶ 打开{side_cn}手模型")

    def _start_io_glove(self):

        if not RUN_GLOVE_SH.is_file():
            self._set_glove_status("run_glove.sh 不存在", "red")
            self.glove_type_var.set(GLOVE_TYPE_OFF)
            self._glove_type = GLOVE_TYPE_OFF
            return
        print(f"[GLOVE] 启动 IO 手套链路: {RUN_GLOVE_SH}")
        try:
            self._glove_proc = subprocess.Popen(
                ["/bin/bash", str(RUN_GLOVE_SH)],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1,
                start_new_session=True)
            self._glove_proc_kind = "io"
            threading.Thread(target=self._glove_read_output, daemon=True).start()
        except Exception as e:
            self._set_glove_status(f"启动失败: {e}", "red")
            self._glove_proc = None
            self._glove_proc_kind = None
            return

        self._on_glove_map_change()
        self._glove_enabled = True
        self._start_hw_flush()
        if self._glove_timer_id is None:
            self._glove_teleop_tick()
        self._set_glove_status("IO 手套运行中", "green")

    def _start_manus_glove(self):

        if not MANUS_BIN.is_file():
            self._set_glove_status("ghand_teleop 未构建", "red")
            self.glove_type_var.set(GLOVE_TYPE_OFF)
            self._glove_type = GLOVE_TYPE_OFF
            return
        env = os.environ.copy()
        ld = env.get("LD_LIBRARY_PATH", "")
        env["LD_LIBRARY_PATH"] = ":".join([str(MANUS_BUILD_DIR)] + ([ld] if ld else []))
        print(f"[GLOVE] 启动 Manus 手套: {MANUS_BIN}")
        try:
            self._glove_proc = subprocess.Popen(
                [str(MANUS_BIN)],
                cwd=str(MANUS_BUILD_DIR),
                env=env,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1,
                start_new_session=True)
            self._glove_proc_kind = "manus"
            threading.Thread(target=self._glove_read_output, daemon=True).start()
            # ghand_teleop 会自己 fork 一个 viewer（绑 15000/15001）。这两个端口
            # 已被本 GUI 占用收 Manus 数据，它绑不上端口、窗口必然静止，还会和
            # GUI 在 15002/15003 开的跟随模型叠成两个窗口——起一个守护线程把它
            # 清掉（见 _kill_app_spawned_viewers）。
            threading.Thread(target=self._kill_app_spawned_viewers,
                             args=(self._glove_proc.pid,), daemon=True).start()
        except Exception as e:
            self._set_glove_status(f"启动失败: {e}", "red")
            self._glove_proc = None
            self._glove_proc_kind = None
            return

        self._start_manus_udp()
        self._on_glove_map_change()
        self._glove_enabled = True
        self._start_hw_flush()
        if self._glove_timer_id is None:
            self._glove_teleop_tick()
        self._set_glove_status("Manus 手套运行中", "green")
        # 模型窗口在收到该侧手套首个数据包时自动弹出（见 _maybe_auto_open_viewer）

    def _start_qn_glove(self):

        # 启能手套按 GHand-Python-SDK-V2.0.2 教程 08.glove_control.py 的直读
        # 通路：手套原始 UDP 流由 GUI 直接收（不再启动 05_qn_viewer_teleop
        # 二进制——其依赖的 qnbot 算法包未随仓库分发，启动即报 no ready
        # compatible stable package version）；动手仍走 hand_hardware，其内部
        # 就是 V2.0.2 的 ghand SDK（paths.yaml 的 adaptive_grasp_src）。
        self._start_qn_udp()
        self._on_glove_map_change()
        self._glove_enabled = True
        self._start_hw_flush()
        if self._glove_timer_id is None:
            self._glove_teleop_tick()
        self._set_glove_status(
            f"启能手套监听 {QN_GLOVE_UDP_IP}:{QN_GLOVE_UDP_PORT}（等待数据）",
            "orange")
        # 模型窗口在收到该侧手套首个数据包时自动弹出（见 _maybe_auto_open_viewer）

    def _qn_udp_bind_failed(self):

        # 接收线程绑定手套流端口失败时回主线程：标红并复位下拉框。
        if self._glove_type != GLOVE_TYPE_QN:
            return
        self._set_glove_status(
            f"启能手套 UDP 绑定失败 ({QN_GLOVE_UDP_IP}:{QN_GLOVE_UDP_PORT})",
            "red")
        self.glove_type_var.set(GLOVE_TYPE_OFF)
        self._glove_type = GLOVE_TYPE_OFF
        self._glove_enabled = False

    def _glove_read_output(self):

        proc = self._glove_proc
        if proc is None:
            return
        try:
            for line in proc.stdout:
                print(f"[GLOVE] {line.rstrip()}")
        except Exception:
            pass
        if self._glove_proc is proc and proc.poll() is not None:
            self.root.after(0, self._glove_proc_exited, proc.returncode)

    def _glove_proc_exited(self, code: int):

        if self._glove_type == GLOVE_TYPE_IO:
            self._set_glove_status(f"桥已退出(码{code})", "red")
        elif self._glove_type == GLOVE_TYPE_MANUS:
            self._set_glove_status(f"Manus 已退出(码{code})", "red")
            self._stop_manus_udp()
        self._glove_proc = None
        self._glove_proc_kind = None

    def _set_video_status(self, key: str, text: str, color: str):

        var = self._video_status_vars.get(key)
        if var is not None:
            var.set(text)
        label = self._video_status_labels.get(key)
        if label is not None:
            label.config(foreground=color)

    def _reset_video_ui(self, key: str, status: str, color: str = "gray"):

        btn = self._video_btn.get(key)
        if btn is not None:
            port = self._video_cfg["ports"].get(key)
            btn.config(text=f"▶ {VIDEO_STREAM_LABELS.get(key, key)}({port})")
        self._set_video_status(key, status, color)

    def _toggle_video_stream(self, key: str):

        if self._video_procs.get(key) is not None:
            self._stop_video_proc(key)
            return
        if shutil.which("gst-launch-1.0") is None:
            self._set_video_status(key, "gst-launch-1.0 未安装", "red")
            return
        port = self._video_cfg["ports"].get(key)
        if not port:
            self._set_video_status(key, "端口未配置", "red")
            return
        label = VIDEO_STREAM_LABELS.get(key, key)
        cmd = ["gst-launch-1.0", "udpsrc", f"port={port}", "!",
               "application/x-rtp,media=video,clock-rate=90000,"
               "encoding-name=H264,payload=96", "!",
               "rtph264depay", "!", "avdec_h264", "!", "videoconvert", "!"]
        if key == "img":
            cmd += ["videoflip", "method=clockwise", "!"]
        cmd += ["textoverlay", f"text={label}({port})", "halignment=left",
                "valignment=bottom", "!",
                "autovideosink", "sync=false"]
        print(f"[VIDEO] 启动 {key} 流: port={port}")
        try:
            proc = subprocess.Popen(
                cmd,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True)
        except Exception as e:
            self._set_video_status(key, f"启动失败: {e}", "red")
            return
        self._video_procs[key] = proc
        self._video_btn[key].config(text="■ 关闭")
        self._set_video_status(key, "运行中", "green")
        if self._video_poll_id is None:
            self._video_poll()

    def _stop_video_proc(self, key: str):

        proc = self._video_procs.pop(key, None)
        if proc is None:
            return
        code = proc.poll()
        try:
            if code is None:
                try:
                    pgid = os.getpgid(proc.pid)
                    own_group = pgid == proc.pid
                except ProcessLookupError:
                    pgid = None
                    own_group = False
                if own_group:
                    os.killpg(pgid, signal.SIGINT)
                else:
                    proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    if own_group:
                        os.killpg(pgid, signal.SIGKILL)
                    else:
                        proc.kill()
                    proc.wait(timeout=2)
        except Exception as e:
            print(f"[VIDEO] stop {key} error: {e}")
        code = proc.poll()
        self._reset_video_ui(key, f"已关闭(码{code})")
        print(f"[VIDEO] {key} 已停止")

    def _stop_all_video(self):

        if self._video_poll_id is not None:
            try:
                self.root.after_cancel(self._video_poll_id)
            except Exception:
                pass
            self._video_poll_id = None
        for key in list(self._video_procs):
            self._stop_video_proc(key)

    def _video_poll(self):

        self._video_poll_id = None
        exited = [(key, proc.poll()) for key, proc in self._video_procs.items()
                  if proc.poll() is not None]
        for key, code in exited:
            if self._video_procs.pop(key, None) is not None:
                self._reset_video_ui(key, f"已退出(码{code})", "red")
                print(f"[VIDEO] {key} 已退出 (码{code})")
        if self._video_procs:
            self._video_poll_id = self.root.after(1000, self._video_poll)

    def _build_video_ui(self):

        pad = {"padx": 6, "pady": 4}
        vf = ttk.LabelFrame(self._page, text="📷 R1 头部相机视频流")
        vf.pack(fill=tk.X, **pad)

        row1 = ttk.Frame(vf)
        row1.pack(fill=tk.X, padx=4, pady=2)
        for key in ("img", "left", "right"):
            port = self._video_cfg["ports"].get(key)
            label = VIDEO_STREAM_LABELS.get(key, key)
            btn = ttk.Button(
                row1, text=f"▶ {label}({port})",
                command=lambda k=key: self._toggle_video_stream(k))
            btn.pack(side=tk.LEFT, padx=2)
            self._video_btn[key] = btn
            var = tk.StringVar(value="未开启")
            self._video_status_vars[key] = var
            status_label = ttk.Label(
                row1, textvariable=var, foreground="gray", font=("", 9))
            status_label.pack(side=tk.LEFT, padx=2)
            self._video_status_labels[key] = status_label

        row2 = ttk.Frame(vf)
        row2.pack(fill=tk.X, padx=4, pady=2)
        depth_btn = ttk.Button(row2, text="▶ 深度图(5000)",
                               command=lambda: self._toggle_video_stream("depth"))
        depth_btn.pack(side=tk.LEFT, padx=2)
        self._video_btn["depth"] = depth_btn
        var = tk.StringVar(value="未开启")
        self._video_status_vars["depth"] = var
        status_label = ttk.Label(
            row2, textvariable=var, foreground="gray", font=("", 9))
        status_label.pack(side=tk.LEFT, padx=2)
        self._video_status_labels["depth"] = status_label

        ttk.Label(
            vf, foreground="gray",
            text="需手机 APP 打开相机预览页推流（画面冻结=机器人已停推，退出重进预览页即可恢复）；深度图=5000 端口灰度流"
        ).pack(anchor=tk.W, padx=6, pady=(0, 2))

    def _glove_teleop_tick(self):

        if not self._glove_enabled:
            self._glove_timer_id = None
            return

        state = self._read_glove_state()
        if state is not None:
            self._glove_bridge_seen = True
            for glove_side in ("left", "right"):
                hand_side = self._glove_map.get(glove_side)
                if hand_side is None:
                    continue
                if hand_side == "left" and self._glove_suppress_left:
                    continue
                if hand_side == "right" and self._glove_suppress_right:
                    continue
                if not self._hw_enabled.get(hand_side):
                    continue
                g = state.get(glove_side) or {}
                if not g.get("tracking_valid"):
                    continue
                joints = g.get("joints") or {}
                if not joints:
                    continue

                mirror = self.glove_mirror_var.get() and (glove_side != hand_side)
                for base in GLOVE_JOINT_BASES:
                    v = joints.get(base)
                    if v is None:
                        continue
                    if mirror and base in GLOVE_MIRROR_JOINTS:
                        v = -v
                    self.targets[f"{hand_side}_{base}"] = float(v)

                self._hw_pending[hand_side] = True
                self._maybe_flush_hw(hand_side)

        self._glove_update_status(state)
        self._glove_timer_id = self.root.after(33, self._glove_teleop_tick)

    def _glove_update_status(self, state: dict | None):

        if not self._glove_enabled:
            return
        if state is None:
            self.glove_status_label.config(
                text="桥未启动/无数据", foreground="red")
        elif not state.get("glove_bridge_running", False):
            self.glove_status_label.config(text="桥已停止", foreground="red")
        else:
            self.glove_status_label.config(text="运行中", foreground="green")

        for gs in ("left", "right"):
            led = self._glove_led.get(gs)
            if led is None:
                continue
            g = (state or {}).get(gs) or {}
            if state is None or not state.get("glove_bridge_running", False):
                led.config(foreground="#666666")
            elif g.get("tracking_valid"):
                led.config(foreground="#43a047")
            else:
                led.config(foreground="#e53935")


    def _build_ui(self):
        pad = {"padx": 6, "pady": 4}


        top = ttk.Frame(self._page)
        top.pack(fill=tk.X, **pad)


        ttk.Separator(top, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=8)
        self.arm_sync_var = tk.BooleanVar(value=False)
        self.arm_sync_cb = ttk.Checkbutton(
            top, text="同步真机 R1",
            variable=self.arm_sync_var,
            command=self._on_arm_sync_toggle)
        self.arm_sync_cb.pack(side=tk.LEFT, padx=4)
        self.arm_sync_label = ttk.Label(top, text="关", foreground="gray",
                                         font=("", 9, "bold"))
        self.arm_sync_label.pack(side=tk.LEFT, padx=2)


        ttk.Separator(top, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6)
        self.hw_left_var = tk.BooleanVar(value=False)
        self.hw_left_cb = ttk.Checkbutton(
            top, text="同步左手 GHand5",
            variable=self.hw_left_var,
            command=lambda: self._on_hw_hand_toggle("left"))
        self.hw_left_cb.pack(side=tk.LEFT, padx=4)
        self.hw_left_label = ttk.Label(top, text="关", foreground="gray",
                                        font=("", 9, "bold"))
        self.hw_left_label.pack(side=tk.LEFT, padx=2)


        self.hw_right_var = tk.BooleanVar(value=False)
        self.hw_right_cb = ttk.Checkbutton(
            top, text="同步右手 GHand5",
            variable=self.hw_right_var,
            command=lambda: self._on_hw_hand_toggle("right"))
        self.hw_right_cb.pack(side=tk.LEFT, padx=4)
        self.hw_right_label = ttk.Label(top, text="关", foreground="gray",
                                         font=("", 9, "bold"))
        self.hw_right_label.pack(side=tk.LEFT, padx=2)


        ttk.Separator(top, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6)
        ttk.Label(top, text="网卡:").pack(side=tk.LEFT, padx=(2, 0))
        _ifaces = _list_ethernet_ifaces()
        _iface_vals = [f"{n} (UP)" if up else n for n, up in _ifaces]
        self.hw_adapter_var = tk.StringVar(value=self._hw_adapter)
        self.hw_adapter_combo = ttk.Combobox(
            top, textvariable=self.hw_adapter_var, values=_iface_vals,
            width=20, state="normal")
        self.hw_adapter_combo.pack(side=tk.LEFT, padx=2)
        self.hw_adapter_combo.bind("<<ComboboxSelected>>", self._on_adapter_change)
        self.hw_adapter_combo.bind("<Return>", self._on_adapter_change)
        ttk.Button(top, text="刷新", command=self._refresh_adapter_list).pack(side=tk.LEFT, padx=2)
        ttk.Button(top, text="扫描", command=self._scan_bus).pack(side=tk.LEFT, padx=2)
        ttk.Label(top, text="分支偏移:").pack(side=tk.LEFT, padx=(6, 0))
        self.hw_slave_offset_var = tk.StringVar(value=str(self._hw_slave_offset))
        ttk.Spinbox(top, from_=0, to=1, increment=1, width=3,
                    textvariable=self.hw_slave_offset_var,
                    command=self._on_adapter_change).pack(side=tk.LEFT, padx=2)


        ttk.Label(top, text="R1 双臂灵巧手控制",
                  font=("", 12, "bold"), foreground="blue").pack(side=tk.RIGHT, padx=10)


        pf = ttk.LabelFrame(self._page, text="快捷预设")
        pf.pack(fill=tk.X, **pad)
        ttk.Button(pf, text="左手张开",
                   command=lambda: self._apply_preset(None, "open", None)
                   ).pack(side=tk.LEFT, **pad)
        ttk.Button(pf, text="右手张开",
                   command=lambda: self._apply_preset(None, None, "open")
                   ).pack(side=tk.LEFT, **pad)


        pico_f = ttk.LabelFrame(self._page, text="PICO 遥操作 (Pico Teleop)")
        pico_f.pack(fill=tk.X, **pad)

        pico_row1 = ttk.Frame(pico_f)
        pico_row1.pack(fill=tk.X, padx=4, pady=2)
        ttk.Label(pico_row1, text="Pico IP:").pack(side=tk.LEFT)
        self.pico_ip_var = tk.StringVar(value=PICO_PC_IP_DEFAULT)
        ttk.Entry(pico_row1, textvariable=self.pico_ip_var, width=14).pack(side=tk.LEFT, padx=4)


        ttk.Label(pico_row1, text="模式:").pack(side=tk.LEFT, padx=(12, 2))
        self.pico_act_var = tk.StringVar(value="toggle")
        ttk.Combobox(pico_row1, textvariable=self.pico_act_var,
                     values=["toggle", "grip"], state="readonly", width=7).pack(side=tk.LEFT, padx=2)


        pico_row_ck = ttk.Frame(pico_f)
        pico_row_ck.pack(fill=tk.X, padx=4, pady=2)
        self.pico_selfcheck_btn = ttk.Button(pico_row_ck, text="🔍 遥操连接自检",
                                             command=self._pico_self_check)
        self.pico_selfcheck_btn.pack(side=tk.LEFT, padx=2)
        ttk.Label(pico_row_ck, text="PICO设备IP:").pack(side=tk.LEFT, padx=(8, 2))
        self.pico_target_ip_var = tk.StringVar(value=PICO_TARGET_IP_DEFAULT)
        ttk.Entry(pico_row_ck, textvariable=self.pico_target_ip_var,
                  width=14).pack(side=tk.LEFT, padx=2)
        self.pico_selfcheck_status_var = tk.StringVar(value="未自检")
        self.pico_selfcheck_label = ttk.Label(pico_row_ck, textvariable=self.pico_selfcheck_status_var,
                                              foreground="gray", font=("", 9))
        self.pico_selfcheck_label.pack(side=tk.LEFT, padx=6)

        pico_row2 = ttk.Frame(pico_f)
        pico_row2.pack(fill=tk.X, padx=4, pady=2)

        self.pico_btn_start = ttk.Button(pico_row2, text="▶ 启用遥操",
                                         command=self._pico_start_teleop)
        self.pico_btn_start.pack(side=tk.LEFT, padx=2)
        self.pico_btn_stop = ttk.Button(pico_row2, text="■ 停止遥操 (回原点)",
                                         command=self._pico_stop_teleop, state=tk.DISABLED)
        self.pico_btn_stop.pack(side=tk.LEFT, padx=2)
        self.pico_btn_pause = ttk.Button(pico_row2, text="⏸ 暂停 (保持当前)",
                                         command=self._pico_pause_teleop, state=tk.DISABLED)
        self.pico_btn_pause.pack(side=tk.LEFT, padx=2)
        self.pico_btn_restart = ttk.Button(pico_row2, text="↻ 重启遥操",
                                            command=self._pico_restart_teleop, state=tk.DISABLED)
        self.pico_btn_restart.pack(side=tk.LEFT, padx=2)
        self.pico_btn_kill = ttk.Button(pico_row2, text="✕ 杀进程",
                                         command=self._pico_kill_teleop_procs)
        self.pico_btn_kill.pack(side=tk.LEFT, padx=2)

        self.pico_status_var = tk.StringVar(value="等待中")
        ttk.Label(pico_row2, textvariable=self.pico_status_var,
                  foreground="gray", font=("", 9, "bold")).pack(side=tk.LEFT, padx=6)


        ttk.Label(pico_row2, text="灵敏度:").pack(side=tk.LEFT, padx=(12, 2))
        self.pico_sens_var = tk.DoubleVar(value=1.5)
        tk.Scale(pico_row2, from_=0.2, to=5.0, resolution=0.1,
                 orient=tk.HORIZONTAL, length=120, showvalue=False,
                 variable=self.pico_sens_var,
                 command=self._pico_on_sensitivity).pack(side=tk.LEFT, padx=2)
        self.pico_sens_label_var = tk.StringVar(value="1.5x")
        ttk.Label(pico_row2, textvariable=self.pico_sens_label_var, width=6).pack(side=tk.LEFT)


        self._pico_led = {}
        ttk.Label(pico_row2, text="左", font=("", 9)).pack(side=tk.LEFT, padx=(12, 1))
        self._pico_led["left"] = ttk.Label(pico_row2, text="●", foreground="#666666", font=("", 13))
        self._pico_led["left"].pack(side=tk.LEFT, padx=(0, 6))
        ttk.Label(pico_row2, text="右", font=("", 9)).pack(side=tk.LEFT)
        self._pico_led["right"] = ttk.Label(pico_row2, text="●", foreground="#666666", font=("", 13))
        self._pico_led["right"].pack(side=tk.LEFT, padx=(0, 4))


        pico_row_home = ttk.Frame(pico_f)
        pico_row_home.pack(fill=tk.X, padx=4, pady=2)
        self.pico_btn_home = ttk.Button(pico_row_home, text="🏠 设置原点",
                                        command=self._set_home)
        self.pico_btn_home.pack(side=tk.LEFT, padx=2)
        self.pico_btn_gohome = ttk.Button(pico_row_home, text="↩ 返回原点",
                                          command=self._go_home)
        self.pico_btn_gohome.pack(side=tk.LEFT, padx=2)
        self.pico_btn_both = ttk.Button(
            pico_row_home,
            text=f"🤝 双臂同时解锁 ({PICO_BOTH_ARM_DELAY:.0f}s后生效)",
            command=self._pico_both_toggle)
        self.pico_btn_both.pack(side=tk.LEFT, padx=6)
        self.pico_both_status_var = tk.StringVar(value="")
        ttk.Label(pico_row_home, textvariable=self.pico_both_status_var,
                  foreground="gray", font=("", 9)).pack(side=tk.LEFT, padx=4)


        pico_row3 = ttk.Frame(pico_f)
        pico_row3.pack(fill=tk.X, padx=4, pady=2)
        self.pico_rec_btn = ttk.Button(pico_row3, text="● 录制",
                                       command=self._pico_toggle_recording)
        self.pico_rec_btn.pack(side=tk.LEFT, padx=2)
        self.pico_rec_status_var = tk.StringVar(value="")
        ttk.Label(pico_row3, textvariable=self.pico_rec_status_var,
                  foreground="gray", font=("", 9)).pack(side=tk.LEFT, padx=4)
        self.pico_play_btn = ttk.Button(pico_row3, text="▶ 回放",
                                        command=self._pico_start_playback,
                                        state=tk.DISABLED)
        self.pico_play_btn.pack(side=tk.LEFT, padx=2)
        self.pico_play_stop_btn = ttk.Button(pico_row3, text="■ 停止回放",
                                              command=self._pico_stop_playback,
                                              state=tk.DISABLED)
        self.pico_play_stop_btn.pack(side=tk.LEFT, padx=2)
        ttk.Label(pico_row3, text="速度:").pack(side=tk.LEFT, padx=(8, 2))
        self.pico_play_speed_var = tk.DoubleVar(value=1.0)
        tk.Spinbox(pico_row3, textvariable=self.pico_play_speed_var,
                   from_=0.1, to=3.0, increment=0.1, width=4).pack(side=tk.LEFT, padx=2)
        self.pico_play_status_var = tk.StringVar(value="")
        ttk.Label(pico_row3, textvariable=self.pico_play_status_var,
                  foreground="gray", font=("", 9)).pack(side=tk.LEFT, padx=4)
        ttk.Button(pico_row3, text="选择文件",
                   command=self._pico_browse_recording).pack(side=tk.RIGHT, padx=2)


        pico_row4 = ttk.Frame(pico_f)
        pico_row4.pack(fill=tk.X, padx=4, pady=(0, 2))
        ttk.Label(pico_row4, text="回放目标:").pack(side=tk.LEFT, padx=(0, 2))
        for _label, _value in (("手臂", "arm"), ("灵巧手", "hand"), ("同时", "both")):
            ttk.Radiobutton(pico_row4, text=_label, value=_value,
                            variable=self._pico_play_target).pack(side=tk.LEFT, padx=4)


        glove_f = ttk.LabelFrame(self._page, text="数据手套遥操灵巧手 (IO / Manus / 启能手套 → GHand5)")
        glove_f.pack(fill=tk.X, **pad)

        glove_row1 = ttk.Frame(glove_f)
        glove_row1.pack(fill=tk.X, padx=4, pady=2)
        ttk.Label(glove_row1, text="手套类型:").pack(side=tk.LEFT)
        self.glove_type_var = tk.StringVar(value=GLOVE_TYPE_OFF)
        glove_type_cb = ttk.Combobox(
            glove_row1, textvariable=self.glove_type_var,
            values=[GLOVE_TYPE_OFF, GLOVE_TYPE_IO, GLOVE_TYPE_MANUS, GLOVE_TYPE_QN],
            state="readonly", width=20)
        glove_type_cb.bind("<<ComboboxSelected>>", lambda e: self._on_glove_type_change())
        glove_type_cb.pack(side=tk.LEFT, padx=4)
        self.glove_status_label = ttk.Label(glove_row1, text="关", foreground="gray",
                                            font=("", 9, "bold"))
        self.glove_status_label.pack(side=tk.LEFT, padx=4)
        ttk.Label(glove_row1, text="(选择手套仅启动数据源；勾选「同步左手/右手」才驱动真机)",
                  foreground="gray").pack(side=tk.LEFT, padx=4)

        glove_row2 = ttk.Frame(glove_f)
        glove_row2.pack(fill=tk.X, padx=4, pady=2)
        ttk.Label(glove_row2, text="左手套 →").pack(side=tk.LEFT)
        self.glove_left_map_var = tk.StringVar(value="左手")
        glove_left_cb = ttk.Combobox(glove_row2, textvariable=self.glove_left_map_var,
                                     values=["左手", "右手", "关"], state="readonly", width=6)
        glove_left_cb.bind("<<ComboboxSelected>>", lambda e: self._on_glove_map_change())
        glove_left_cb.pack(side=tk.LEFT, padx=4)
        ttk.Label(glove_row2, text="右手套 →").pack(side=tk.LEFT, padx=(16, 0))
        self.glove_right_map_var = tk.StringVar(value="右手")
        glove_right_cb = ttk.Combobox(glove_row2, textvariable=self.glove_right_map_var,
                                      values=["左手", "右手", "关"], state="readonly", width=6)
        glove_right_cb.bind("<<ComboboxSelected>>", lambda e: self._on_glove_map_change())
        glove_right_cb.pack(side=tk.LEFT, padx=4)
        self.glove_mirror_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(glove_row2, text="跨手镜像(翻转外展关节)",
                        variable=self.glove_mirror_var).pack(side=tk.LEFT, padx=(16, 0))

        self._glove_led = {}
        ttk.Label(glove_row2, text="  手套:", foreground="gray").pack(side=tk.LEFT, padx=(12, 0))
        self._glove_led["left"] = ttk.Label(glove_row2, text="●", foreground="#666666", font=("", 13))
        self._glove_led["left"].pack(side=tk.LEFT, padx=(2, 6))
        self._glove_led["right"] = ttk.Label(glove_row2, text="●", foreground="#666666", font=("", 13))
        self._glove_led["right"].pack(side=tk.LEFT, padx=(0, 4))

        glove_row3 = ttk.Frame(glove_f)
        glove_row3.pack(fill=tk.X, padx=4, pady=2)
        for side in ("left", "right"):
            btn = ttk.Button(
                glove_row3,
                text=f"▶ 打开{'左' if side == 'left' else '右'}手模型",
                command=lambda s=side: self._toggle_hand_viewer(s))
            btn.pack(side=tk.LEFT, padx=4)
            self._viewer_btn[side] = btn
        ttk.Label(glove_row3, text="(GHand Native Viewer 模型窗口：选「Manus 手套」"
                                  "运行后自动弹出并跟随手套，也可用按钮手动开/关)",
                  foreground="gray").pack(side=tk.LEFT, padx=4)






        grip_frame = ttk.LabelFrame(self._page, text="抓握力度")
        grip_frame.pack(fill=tk.X, **pad)


        left_grip_row = ttk.Frame(grip_frame)
        left_grip_row.pack(fill=tk.X, padx=4, pady=2)
        ttk.Label(left_grip_row, text="左手:", width=8).pack(side=tk.LEFT)
        self.grip_left_var = tk.DoubleVar(value=0.0)
        self.grip_left_label_var = tk.StringVar(value="L:0%")
        tk.Scale(left_grip_row, from_=0.0, to=1.0, resolution=0.02,
                 orient=tk.HORIZONTAL, length=300, showvalue=False,
                 variable=self.grip_left_var,
                 command=lambda v: self._on_grip_change("left", v)
                 ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=4)
        ttk.Label(left_grip_row, textvariable=self.grip_left_label_var, width=6).pack(side=tk.LEFT)


        right_grip_row = ttk.Frame(grip_frame)
        right_grip_row.pack(fill=tk.X, padx=4, pady=2)
        ttk.Label(right_grip_row, text="右手:", width=8).pack(side=tk.LEFT)
        self.grip_right_var = tk.DoubleVar(value=0.0)
        self.grip_right_label_var = tk.StringVar(value="R:0%")
        tk.Scale(right_grip_row, from_=0.0, to=1.0, resolution=0.02,
                 orient=tk.HORIZONTAL, length=300, showvalue=False,
                 variable=self.grip_right_var,
                 command=lambda v: self._on_grip_change("right", v)
                 ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=4)
        ttk.Label(right_grip_row, textvariable=self.grip_right_label_var, width=6).pack(side=tk.LEFT)


        agf = ttk.LabelFrame(self._page, text="自适应抓取 (触觉闭环)")
        agf.pack(fill=tk.X, **pad)
        ag_row = ttk.Frame(agf)
        ag_row.pack(fill=tk.X, padx=4, pady=4)
        ttk.Label(ag_row, text="物体:").pack(side=tk.LEFT)
        self._ag_obj_var = tk.StringVar(value="mineral_water_bottle_500ml")
        ag_cb = ttk.Combobox(ag_row, textvariable=self._ag_obj_var,
                             values=self._ag_objects, width=28, state="readonly")
        ag_cb.pack(side=tk.LEFT, padx=4)
        ttk.Label(ag_row, text="保持(s):").pack(side=tk.LEFT, padx=(12, 0))
        self._ag_hold_var = tk.StringVar(value="5.0")
        ttk.Entry(ag_row, textvariable=self._ag_hold_var, width=6).pack(side=tk.LEFT, padx=4)
        self._ag_btn_left = ttk.Button(ag_row, text="左手抓取",
                                        command=lambda: self._on_adaptive_grasp("left"))
        self._ag_btn_left.pack(side=tk.LEFT, padx=4)
        self._ag_btn_right = ttk.Button(ag_row, text="右手抓取",
                                         command=lambda: self._on_adaptive_grasp("right"))
        self._ag_btn_right.pack(side=tk.LEFT, padx=4)
        self._ag_btn_both = ttk.Button(ag_row, text="双手同时",
                                        command=lambda: self._on_adaptive_grasp("both"))
        self._ag_btn_both.pack(side=tk.LEFT, padx=4)


        self._ag_status_label = ttk.Label(ag_row, text="就绪", foreground="gray")
        self._ag_status_label.pack(side=tk.LEFT, padx=10)


        self._build_video_ui()


        nb_row = ttk.Frame(self._page)
        nb_row.pack(fill=tk.BOTH, expand=True, **pad)
        nb = ttk.Notebook(nb_row)
        nb.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.arm_tab = ttk.Frame(nb)
        self.left_hand_tab = ttk.Frame(nb)
        self.right_hand_tab = ttk.Frame(nb)
        nb.add(self.arm_tab, text="R1手臂 (14自由度)")
        nb.add(self.left_hand_tab, text="左手 (13自由度)")
        nb.add(self.right_hand_tab, text="右手 (13自由度)")

        # 错误分析：与「右手 (13自由度)」标签页平齐，放在标签栏右侧
        _err_style = ttk.Style()
        _err_style.configure("Danger.TButton", foreground="white",
                             background="#d32f2f", font=("", 10, "bold"))
        _err_style.map("Danger.TButton",
                       background=[("active", "#b71c1c"), ("pressed", "#8b0000")])
        ttk.Button(nb_row, text="错误分析",
                   command=self._open_error_window, style="Danger.TButton"
                   ).pack(side=tk.LEFT, anchor="n", padx=(4, 0), pady=(2, 0))

        head_ref_frame = ttk.LabelFrame(self.arm_tab, text="标定参考位（头部+腰部，手眼标定用）")
        head_ref_frame.pack(fill=tk.X, padx=4, pady=4)
        head_ref_row = ttk.Frame(head_ref_frame)
        head_ref_row.pack(fill=tk.X, padx=4, pady=4)
        ttk.Button(head_ref_row, text="📌 记住当前位为参考位",
                   command=self._head_ref_save).pack(side=tk.LEFT, padx=2)
        ttk.Button(head_ref_row, text="🎯 回参考位（头+腰）",
                   command=self._head_ref_go).pack(side=tk.LEFT, padx=2)
        ttk.Button(head_ref_row, text="🧭 记头部零点（先摆正头）",
                   command=self._head_zero_calib).pack(side=tk.LEFT, padx=2)
        self._head_ref_status_var = tk.StringVar(value="参考位文件: calib/head_ref.json")
        self._head_ref_status_label = ttk.Label(head_ref_row, textvariable=self._head_ref_status_var,
                                                foreground="gray")
        self._head_ref_status_label.pack(side=tk.LEFT, padx=8)
        if HEAD_REF_FILE.exists():
            try:
                d = json.loads(HEAD_REF_FILE.read_text(encoding="utf-8"))
                w_txt = (f" w={math.degrees(float(d['waist_yaw'])):+.1f}°"
                         if "waist_yaw" in d else "")
                self._head_ref_status_var.set(
                    f"已存参考位 p={math.degrees(float(d['head_pitch'])):+.1f}° "
                    f"y={math.degrees(float(d['head_yaw'])):+.1f}°{w_txt}")
                self._head_ref_status_label.config(foreground="green")
            except (OSError, ValueError, KeyError):
                pass

        self._build_sliders(self.arm_tab, R1_ARM_JOINTS)
        self._build_sliders(self.left_hand_tab, LEFT_HAND_JOINTS)
        self._build_sliders(self.right_hand_tab, RIGHT_HAND_JOINTS)


        hint = ttk.LabelFrame(self._page, text="架构说明")
        hint.pack(fill=tk.X, **pad)
        ttk.Label(hint, justify=tk.LEFT, foreground="gray", text=(
            "勾选 [✓] 同步真机 R1 后拖动滑块即可控制真实机器人。需先启动桥接程序。\n"
            "勾选 [✓] 同步左手/右手 GHand5 后连接灵巧手硬件。\n"
            "  网卡在顶部下拉框选择；双手经 EtherCAT 分支器(从站0)连接时点「扫描」自动识别。\n"
            "自适应抓取: 需开启触觉传感器 (tactile_open), 使用 AdaptiveGrasper 闭环控制。\n"
            "视频: 需先在手机 APP 开启推流服务并关闭 video_hub；深度图需 sudo unitree_depth_start。\n"
            f"真机: /dev/shm{SHM_CMD_NAME}"
        )).pack(padx=6, pady=4)


        self.root.after(500, self._pico_idle_poll)

        self.root.after(100, self._pico_gesture_tick)

    def _build_sliders(self, parent: ttk.Frame, names: list[str]):
        for name in names:
            base_name = name.split("left_", 1)[-1] if "left_" in name else \
                        name.split("right_", 1)[-1]
            hw = HAND_HW_LIMITS_DEG.get(base_name)
            if hw:
                lo, hi = math.radians(hw[0]), math.radians(hw[1])
            else:
                lo, hi = self.limits.get(name, (-3.14, 3.14))
            f = ttk.Frame(parent)
            f.pack(fill=tk.X, padx=4, pady=2)
            ttk.Label(f, text=name, width=28).pack(side=tk.LEFT)
            var = tk.DoubleVar(value=0.0)
            scale = tk.Scale(f, from_=lo, to=hi, resolution=0.001,
                             orient=tk.HORIZONTAL, length=280, variable=var,
                             command=lambda _v, n=name: self._on_slider(n))
            scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
            scale.bind("<ButtonPress-1>",
                       lambda _e, n=name: self._dragging.add(n))
            scale.bind("<ButtonRelease-1>",
                       lambda _e, n=name: self._dragging.discard(n))
            self.sliders[name] = scale
            self.slider_vars[name] = var
            self._slider_base[name] = 0.0


def main():
    root = tk.Tk()
    app = R1GHandDirectGUI(root)

    root.protocol("WM_DELETE_WINDOW", app._on_close)
    root.mainloop()


if __name__ == "__main__":
    main()

