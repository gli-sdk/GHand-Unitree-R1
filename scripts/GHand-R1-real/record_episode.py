#!/usr/bin/env python3
"""R1 双臂双手 + 腕部/头部相机数据采集(独立进程,按键启停,每集一个 HDF5)。

数据源(全部只读,本进程不占用任何控制通道):
  臂状态   /dev/shm/r1ghand_bridge_state —— r1_arm_json_bridge.cpp 500Hz 写。
           q/dq/tau ×13;其中行 10/11/12 为头 pitch/头 yaw/腰 yaw,按采集方案
           不记录,只落前 10 个臂关节行(顺序见 ARM_JOINT_NAMES)。
           旧版桥只有 q[13](52B 前缀兼容)→ 自动降级,dq/tau 留空并写 attrs。
  臂指令   /dev/shm/r1ghand_bridge_shm —— GUI 发给桥的当前目标;
           仅在 write_counter 变化时记一条事件(q_target 只取前 10 行)。
  手反馈   /dev/shm/r1ghand_fb_{L,R}.bin —— GUI(hand_hardware)~1kHz 写,本进程只读
           (协议见 record_ipc.py)。pos 弧度;vel/torque 为 SDK 反馈原始单位,
           由上电探针 probe_feedback_fields.py 校准后另行标注。
  腕部相机 两个 icspring USB 相机(/dev/videoN,自动识别,可 --wrist-l/--wrist-r
           指定或 --swap 交换左右)。
  头部相机 UDP 5001 RTP/H264 全景 —— gst-launch 解码,videoflip clockwise 后
           1280x720 BGR(管线同 hand_eye_calib/common.py StreamReader)。
           注意: UDP 单播两个接收者随机投递,本进程运行期间 GUI 的 img 全景
           窗口必须保持关闭(GUI 控制窗口本体不受影响)。

按键(预览窗口聚焦;--no-preview 时在终端输入并回车):
  Space   开始 / 结束一集(结束 = 保存 ep_*.h5)
  C       取消当前集(删除文件,不保存)
  Q/ESC   退出(若在录,先保存当前集)

写盘: 各流只往内存缓冲追加(时间戳统一为 monotonic 基准 —— 本机同
CLOCK_MONOTONIC,桥 steady_clock t_ns 与其同基),主循环每 ~1s 批量写入 HDF5
并 flush;一集结束写根 attrs。中途崩溃最多丢最后 ~1s,文件仍合法可读。

用法:
  python3 record_episode.py                 # 默认自动找两个 icspring 相机
  python3 record_episode.py --check         # 只做环境自检,不录像
  python3 record_episode.py --swap          # 左右腕部相机对调
  python3 record_episode.py --no-preview --out-dir /data/capture
  python3 record_episode.py --head-fps 15 --jpeg-q 55

依赖: numpy cv2 h5py gst-launch-1.0(h5py 缺失: pip install h5py)。
约束: 本文件不 import hand_hardware(顶层依赖 pysoem/GHand SDK),与 GUI 手
驱动是两个进程,只经 record_ipc 共享内存环通信。
"""
import argparse
import os
import select
import signal
import struct
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np

# --------------------------------------------------------------------------- #
# 布局常量(与 r1_arm_json_bridge.cpp / hand_eye_calib/common.py / record_ipc 对齐)
# --------------------------------------------------------------------------- #

STATE_SHM_PATH = "/dev/shm/r1ghand_bridge_state"
STATE_FULL = struct.Struct("<13f13f13f4x2Q")    # 新桥 176B: q|dq|tau|4x|t_ns|seq
STATE_OLD = struct.Struct("<13f")                # 旧桥 52B: 只有 q(前缀兼容)

CMD_SHM_PATH = "/dev/shm/r1ghand_bridge_shm"     # active|write_counter|targets[13]=64B
CMD_STRUCT = struct.Struct("<ii13f4x")

# 13 行顺序(桥 DDS_IDX 行序,同 common.py SHM_JOINT_NAMES / hardware.yaml):
SHM_JOINT_NAMES = [
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint",
    "head_pitch_joint", "head_yaw_joint", "waist_yaw_joint",
]
ARM_JOINT_NAMES = SHM_JOINT_NAMES[:10]           # 方案: 只记录 10 个臂关节
N_ARM = len(ARM_JOINT_NAMES)

# 手环 18 槽标签(idx=id-1): 镜像 hand_hardware.JOINT_SLOT_NAMES
# (hardware.yaml joint_base_to_ghand_id 按 id 升序取首别名;id 5/9/12/15/18 无关节)
HAND_SLOT_NAMES = [
    "thumb_mcp", "thumb_tmc_fe", "thumb_tmc_aa", "thumb_tmc_ps", "",
    "index_pip", "index_mcp", "ff_mcp_aa", "",
    "middle_pip", "middle_mcp", "",
    "ring_pip", "ring_mcp", "",
    "little_pip", "little_mcp", "",
]

HEAD_W, HEAD_H = 1280, 720
HEAD_PORT = 5001
KIND_FB, KIND_CMD = 1, 2
RING_NAMES = {"left": "/dev/shm/r1ghand_fb_L.bin",
              "right": "/dev/shm/r1ghand_fb_R.bin"}
V4L = "/sys/class/video4linux"
ROOT = Path(__file__).resolve().parents[2]       # 仓库根(默认录到 <仓库>/recordings)


# --------------------------------------------------------------------------- #
# 探测: icspring 腕部相机 / UVC 打开
# --------------------------------------------------------------------------- #

def find_icspring():
    """名字含 icspring 的 UVC 采集设备 [(index, dev_name),...],按 /dev 号排序。

    UVC 相机常带同名的 companion metadata 节点(如 video3/video5,不是采集
    设备,试开必败)——逐个试开过滤,避免默认左右腕选到它们。"""
    out = []
    for p in sorted(Path(V4L).glob("video*")):
        try:
            dev = (p / "name").read_text().strip()
        except OSError:
            continue
        if "icspring" not in dev:
            continue
        idx = int(p.name[len("video"):])
        cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)   # 试开: metadata 节点会失败
        if cap.isOpened():
            cap.release()
            out.append((idx, dev))
    return out


def open_wrist_cam(index, width):
    """打开 /dev/video{index},尽量按 width 设宽度,读到一帧才算成功。"""
    cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
    if not cap.isOpened():          # 该后端不可用 → 退化为默认后端
        cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)
    if width:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)   # 高度由驱动按格式配(640x480/1280x720…)
    cap.set(cv2.CAP_PROP_FPS, 30)                  # 某些 UVC 不生效,读帧后按实际说明
    for _ in range(20):
        ok, frame = cap.read()
        if ok and frame is not None:
            h, w = frame.shape[:2]
            return cap, w, h
    cap.release()
    return None


# --------------------------------------------------------------------------- #
# 数据源
# --------------------------------------------------------------------------- #

class ArmReader:
    """读臂状态 SHM + 指令 SHM;新 seq / 新 write_counter 才产出一行。"""

    def __init__(self):
        self.full_mode = False
        self._old_mode = False
        self._state_fd = None
        self._cmd_fd = None
        if os.path.exists(STATE_SHM_PATH):
            try:
                sz = os.path.getsize(STATE_SHM_PATH)
                self.full_mode = sz >= STATE_FULL.size
                self._old_mode = not self.full_mode and sz >= STATE_OLD.size
                if self.full_mode or self._old_mode:
                    self._state_fd = os.open(STATE_SHM_PATH, os.O_RDONLY)
            except OSError:
                pass
        if os.path.exists(CMD_SHM_PATH):
            try:
                self._cmd_fd = os.open(CMD_SHM_PATH, os.O_RDONLY)
            except OSError:
                pass
        self._last_seq = None
        self._last_ctr = None
        self.got_state = False
        self.got_cmd = False
        self.nsamples = 0
        self.state_buf = []      # [(t_ns, q10 np.f32, dq10|None, tau10|None), ...]
        self.cmd_buf = []        # [(t_ns, q_target10 np.f32), ...]

    @property
    def desc(self):
        if self.full_mode:
            return "状态SHM 176B(新桥,含 dq/tau/seq)"
        if self._old_mode:
            return "状态SHM 52B(旧桥,无 dq/tau —— 需换新二进制)"
        return "状态SHM 不存在(桥未启动)"

    def read_state_shm(self):
        if self._state_fd is None:
            return None
        try:
            os.lseek(self._state_fd, 0, os.SEEK_SET)
            buf = os.read(self._state_fd, STATE_FULL.size)
        except OSError:
            return None
        if len(buf) < STATE_OLD.size:
            return None
        if self.full_mode and len(buf) >= STATE_FULL.size:
            vals = STATE_FULL.unpack(buf[:STATE_FULL.size])
            t, seq = vals[-2], vals[-1]
            if seq == self._last_seq:
                return None
            self._last_seq = seq
            return (t if t else time.monotonic_ns(),
                    np.asarray(vals[0:13], np.float32),
                    np.asarray(vals[13:26], np.float32),
                    np.asarray(vals[26:39], np.float32))
        if self._old_mode:
            vals = STATE_OLD.unpack(buf[:STATE_OLD.size])
            return (time.monotonic_ns(),
                    np.asarray(vals, np.float32), None, None)
        return None

    def read_cmd_shm(self):
        if self._cmd_fd is None:
            return None
        try:
            os.lseek(self._cmd_fd, 0, os.SEEK_SET)
            buf = os.read(self._cmd_fd, CMD_STRUCT.size)
        except OSError:
            return None
        if len(buf) < CMD_STRUCT.size:
            return None
        _, ctr, *targets = CMD_STRUCT.unpack(buf[:CMD_STRUCT.size])
        if ctr == self._last_ctr:
            return None
        self._last_ctr = ctr
        return (time.monotonic_ns(), np.asarray(targets[:N_ARM], np.float32))

    def poll(self, recording: bool):
        st = self.read_state_shm()
        if st is not None:
            self.nsamples += 1
            self.got_state = True
            if recording:
                t, q, dq, tau = st
                self.state_buf.append((t, q[:N_ARM],
                                       dq[:N_ARM] if dq is not None else None,
                                       tau[:N_ARM] if tau is not None else None))
        cm = self.read_cmd_shm()
        if cm is not None:
            self.got_cmd = True
            if recording:
                self.cmd_buf.append(cm)
        return st is not None


class RingReader:
    """单侧手反馈环读端(record_ipc 协议的只读实现,含环头解析)。"""

    HDR = np.dtype([("magic", "S8"), ("version", "<u4"), ("joint_count", "<u4"),
                    ("slot_bytes", "<u4"), ("slot_count", "<u4"),
                    ("writer_pid", "<u8"), ("created_mono_ns", "<u8"),
                    ("head_seq", "<u8"), ("reserved", "<u8"), ("reserved_pad", "<u8")])
    SLOT = np.dtype([("kind", "<u4"), ("reserved", "<u4"), ("t_ns", "<u8"),
                     ("f", "<f4", (60,))])
    MAGIC = b"R1GHFB01"
    HDR_BYTES, SLOT_BYTES = 64, 256

    def __init__(self, side: str):
        import mmap
        self.side = side
        self.path = RING_NAMES[side]
        self.valid = False
        self.writer_pid = 0
        self.writer_alive = False
        self.dropped = 0
        self._head = 0
        self._next = 0
        self._slots = None
        self._hdr = None
        self._n_slots = 0
        if not (os.path.exists(self.path)
                and os.path.getsize(self.path) >= self.HDR_BYTES + self.SLOT_BYTES):
            return
        try:
            size = os.path.getsize(self.path)
            fd = os.open(self.path, os.O_RDONLY)
            try:
                mm = mmap.mmap(fd, size, mmap.MAP_SHARED, mmap.PROT_READ)
            finally:
                os.close(fd)
            base = np.ndarray((size,), "<u1", buffer=mm)
            self._hdr = base[:self.HDR_BYTES].view(self.HDR)[0]
            self._n_slots = (size - self.HDR_BYTES) // self.SLOT_BYTES
            self._slots = base[self.HDR_BYTES:self.HDR_BYTES
                               + self._n_slots * self.SLOT_BYTES].view(self.SLOT)
            if bytes(self._hdr["magic"]) != self.MAGIC:
                self._slots = None
                return
            self.valid = True
            self.writer_pid = int(self._hdr["writer_pid"])
            self._head = self._next = int(self._hdr["head_seq"])
        except (OSError, ValueError):
            self.valid = False

    def pid_alive(self) -> bool:
        if self.writer_pid <= 0:
            return False
        try:
            os.kill(self.writer_pid, 0)
            return True
        except ProcessLookupError:
            return False
        except PermissionError:
            return True

    def refresh(self):
        if self.valid:
            self._head = int(self._hdr["head_seq"])
            self.writer_alive = self.pid_alive()

    def drain(self, recording: bool):
        """拉取新事件 [(kind, t_ns, f60 np.f32),...];recording=False 时只丢弃。"""
        if not self.valid:
            return []
        self.refresh()
        n = self._head - self._next
        if n <= 0:
            return []
        if n > self._n_slots:
            self.dropped += n - self._n_slots
            self._next = self._head - self._n_slots
            n = self._n_slots
        idx = (self._next + np.arange(n, dtype="<u8")) % self._n_slots
        s = self._slots[idx]
        self._next = self._head
        if not recording:
            return []
        out = []
        for k, ts, f in zip(s["kind"], s["t_ns"], s["f"]):
            out.append((int(k), int(ts), np.array(f, np.float32)))
        return out


class WristCam:
    """一路腕部 UVC: 常开轮询;录制时逐帧编码进缓冲;保留 _prev 供预览。"""

    def __init__(self, name: str, index, args, status: dict):
        self.name = name
        self.index = index
        self.args = args
        self.status = status
        self.cap = None
        self.w = self.h = 0
        self.nframes = 0
        self.dead = False
        self._prev = None
        self.t_buf = []
        self.img_buf = []

    def open_(self) -> bool:
        got = open_wrist_cam(self.index, self.args.wrist_w)
        if got is None:
            self.status[self.name] = f"video{self.index} 打不开/不出图"
            return False
        self.cap, self.w, self.h = got
        self.status[self.name] = f"video{self.index} {self.w}x{self.h}"
        return True

    def poll(self, recording: bool):
        """每轮至多取一帧(read 在驱动无缓冲帧时阻塞到下一帧,自动限速)。"""
        if self.cap is None or self.dead:
            return
        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.dead = True
            self.status[self.name] += " | 断流"
            return
        self.nframes += 1
        self._prev = frame                       # 预览用(只保留最新一帧)
        if recording:
            t_arrive = time.monotonic_ns()       # 记到达时刻(编码前)
            okj, jpg = cv2.imencode(".jpg", frame,
                                    [cv2.IMWRITE_JPEG_QUALITY, self.args.jpeg_q])
            if okj:
                self.t_buf.append(t_arrive)
                self.img_buf.append(jpg.tobytes())

    def close(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None


class HeadCam:
    """UDP 5001 全景: gst-launch 解码到 stdout,进程常开(启动即尝试)。

    一直消费端口防 UDP 积压;仅录制且距上次 ≥1/fps 的新帧才编码进缓冲。
    gst 意外退出(端口占用/机器人停推)3s 后自动重启。
    """

    FRAME_BYTES = HEAD_W * HEAD_H * 3
    PIPELINE = ["gst-launch-1.0", "-q", "udpsrc", f"port={HEAD_PORT}", "!",
                "application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96", "!",
                "rtph264depay", "!", "avdec_h264", "!", "videoconvert", "!",
                "video/x-raw,format=BGR", "!", "videoflip", "method=clockwise", "!",
                "filesink", "location=/dev/stdout"]

    def __init__(self, args, status: dict, warmup: int = 10):
        self.args = args
        self.status = status
        self.warmup = warmup
        self.proc = None
        self.buf = b""
        self.last_frame = None                   # (t_mono_ns, BGR frame)
        self.last_saved = 0.0
        self.seen = False
        self.nframes = 0
        self.t_buf = []
        self.img_buf = []
        self._last_relaunch = 0.0
        self._start()

    def _start(self):
        try:
            self.proc = subprocess.Popen(self.PIPELINE, stdout=subprocess.PIPE,
                                         stderr=subprocess.DEVNULL, bufsize=0,
                                         start_new_session=True)
            os.set_blocking(self.proc.stdout.fileno(), False)
            self._last_relaunch = time.monotonic()
            self.buf = b""
        except OSError:
            self.proc = None

    def poll(self, recording: bool, fps: float):
        if self.proc is None:
            if time.monotonic() - self._last_relaunch > 3.0:
                self._start()
            return
        if self.proc.poll() is not None:         # gst 已退出 → 等重启节拍
            self.proc = None
            return
        while True:
            r, _, _ = select.select([self.proc.stdout], [], [], 0.0)
            if not r:
                break
            chunk = os.read(self.proc.stdout.fileno(), 1 << 20)
            if not chunk:
                self.proc = None
                return
            self.buf += chunk
            n = len(self.buf) // self.FRAME_BYTES
            if n:
                frame = np.frombuffer(self.buf[(n - 1) * self.FRAME_BYTES
                                                :n * self.FRAME_BYTES],
                                      np.uint8).reshape(HEAD_H, HEAD_W, 3)
                self.buf = self.buf[n * self.FRAME_BYTES:]
                if self.warmup > 0:
                    self.warmup -= 1
                    continue                    # 跳过解码器头几帧
                self.last_frame = (time.monotonic_ns(), frame)
                self.seen = True
                self.nframes += 1
                if self.nframes % 30 == 1:       # 状态文本 30 帧一刷
                    self.status["head"] = (f"全景 {HEAD_W}x{HEAD_H} 流OK"
                                           f" ({self.nframes}帧)")
                if recording and (self.last_frame[0] - self.last_saved) / 1e9 >= 1.0 / fps:
                    self.last_saved = self.last_frame[0]
                    okj, jpg = cv2.imencode(".jpg", frame,
                                            [cv2.IMWRITE_JPEG_QUALITY, self.args.jpeg_q])
                    if okj:
                        self.t_buf.append(self.last_frame[0])
                        self.img_buf.append(jpg.tobytes())
                if len(self.buf) > 4 * self.FRAME_BYTES:   # 兜底防残帧堆积
                    self.buf = self.buf[-self.FRAME_BYTES:]

    def stop(self):
        if self.proc is not None:
            try:
                os.killpg(self.proc.pid, signal.SIGINT)
                self.proc.wait(timeout=3)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                try:
                    os.killpg(self.proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            self.proc = None


# --------------------------------------------------------------------------- #
# HDF5(只由主循环单线程写入,避免 h5py 并发)
# --------------------------------------------------------------------------- #

def _mk_ds(g, path, dtype, shape=(0,)):
    """按秩生成可增长数据集: 1D 用 chunk(4096,),更高维用 (1024,)+shape[1:]。"""
    shape = tuple(shape)
    if len(shape) == 1:
        chunks, maxshape = (4096,), (None,)
    else:
        chunks = (1024,) + shape[1:]
        maxshape = (None,) + shape[1:]
    return g.create_dataset(path, shape, maxshape=maxshape, chunks=chunks, dtype=dtype)


class EpisodeWriter:
    """一集的 HDF5 出口: 打开即建好全部数据集,主循环每 ~1s flush_buffers。"""

    def __init__(self, path: str, arms_full: bool):
        import h5py
        self.f = h5py.File(path, "w")
        self.arms_full = arms_full
        self.counts = {"arm": 0, "cmd_arm": 0, "fb_L": 0, "cmd_L": 0,
                       "fb_R": 0, "cmd_R": 0, "head": 0,
                       "wrist_left": 0, "wrist_right": 0}

        g = self.f.create_group("arm")           # 臂状态(500Hz 采样,10 关节)
        self.d_arm_t = _mk_ds(g, "t", "<u8")
        self.d_arm_q = _mk_ds(g, "q", "<f4", (0, N_ARM))
        self.d_arm_dq = _mk_ds(g, "dq", "<f4", (0, N_ARM))
        self.d_arm_tau = _mk_ds(g, "tau", "<f4", (0, N_ARM))
        g.attrs["joint_names"] = ARM_JOINT_NAMES
        g.attrs["units"] = "q: rad; dq: rad/s; tau: N*m(桥 LowState 原始值)"

        g = self.f.create_group("cmd/arm")       # 臂目标指令(事件流)
        self.d_cmd_t = _mk_ds(g, "t", "<u8")
        self.d_cmd_q = _mk_ds(g, "q_target", "<f4", (0, N_ARM))
        g.attrs["joint_names"] = ARM_JOINT_NAMES
        g.attrs["note"] = "write_counter 变化时记录当前目标快照(含未动作时按住的值)"

        self.hand_ds = {}
        for side in ("left", "right"):
            g = self.f.create_group(f"hand/{side}")
            g.attrs["joint_names"] = [n if n else f"(无关节,槽{id_})"
                                      for id_, n in enumerate(HAND_SLOT_NAMES, start=1)]
            g.attrs["fb_units"] = ("pos: rad(已按 SDK 反馈弧度记录); vel/torque: "
                                   "SDK 原始单位(见上电探针报告)")
            g.attrs["cmd_units"] = ("位置模式=目标弧度(NaN=未指令该关节); 力矩模式=SDK 力矩; "
                                    "speed/torque 为 0-100%")
            d = {}
            d["t"] = _mk_ds(g, "fb_t", "<u8")
            d["pos"] = _mk_ds(g, "fb_pos", "<f4", (0, 18))
            d["vel"] = _mk_ds(g, "fb_vel", "<f4", (0, 18))
            d["trq"] = _mk_ds(g, "fb_torque", "<f4", (0, 18))
            d["ct"] = _mk_ds(g, "cmd_t", "<u8")
            d["ctgt"] = _mk_ds(g, "cmd_target", "<f4", (0, 18))
            d["cspd"] = _mk_ds(g, "cmd_speed", "<f4")
            d["cspd"].attrs["units"] = "%"
            d["ctrq"] = _mk_ds(g, "cmd_torque", "<f4")
            d["ctrq"].attrs["units"] = "%"
            d["cmode"] = _mk_ds(g, "cmd_mode", "<f4")
            self.hand_ds[side] = d

        self.img_ds = {}
        for cam in ("head", "wrist_left", "wrist_right"):
            g = self.f.create_group(f"images/{cam}")
            t_ds = _mk_ds(g, "t", "<u8")
            j_ds = g.create_dataset("jpeg", (0,), maxshape=(None,),
                                    chunks=(2048,), dtype=h5py.vlen_dtype("uint8"))
            self.img_ds[cam] = (t_ds, j_ds)
            g.attrs["note"] = "t = 进采集进程的 monotonic_ns;离线按各流 t 对齐"

        a = self.f.attrs
        a["format_version"] = 1
        a["recorded_by"] = "record_episode.py"
        a["arms_recorded"] = ARM_JOINT_NAMES
        a["omitted_rows"] = ["head_pitch_joint", "head_yaw_joint", "waist_yaw_joint"]
        a["hand_slots"] = HAND_SLOT_NAMES
        if not arms_full:
            a["arm_warning"] = "旧桥 SHM(仅 q): dq/tau 数据集恒空;请换新桥二进制"

    def _grow(self, ds, rows):
        cur = ds.shape[0]
        ds.resize(cur + len(rows), axis=0)
        ds[cur:] = rows
        return cur

    def flush_buffers(self, state: ArmReader, hands: dict, head: HeadCam, wrists: dict):
        """把各源缓冲并入文件(调用方保证单线程)。"""
        c = self.counts
        n = len(state.state_buf)
        if n:
            self._grow(self.d_arm_t, np.asarray([r[0] for r in state.state_buf], np.uint64))
            self._grow(self.d_arm_q, np.asarray([r[1] for r in state.state_buf], np.float32))
            if self.arms_full:
                self._grow(self.d_arm_dq,
                           np.asarray([r[2] for r in state.state_buf], np.float32))
                self._grow(self.d_arm_tau,
                           np.asarray([r[3] for r in state.state_buf], np.float32))
            c["arm"] += n
            state.state_buf = []
        n = len(state.cmd_buf)
        if n:
            self._grow(self.d_cmd_t, np.asarray([r[0] for r in state.cmd_buf], np.uint64))
            self._grow(self.d_cmd_q, np.asarray([r[1] for r in state.cmd_buf], np.float32))
            c["cmd_arm"] += n
            state.cmd_buf = []

        for side, d in self.hand_ds.items():
            fb, cm = hands[side]
            tag = "L" if side == "left" else "R"
            n = len(fb)
            if n:
                self._grow(d["t"], np.asarray([r[1] for r in fb], np.uint64))
                self._grow(d["pos"], np.asarray([r[2][0:18] for r in fb], np.float32))
                self._grow(d["vel"], np.asarray([r[2][18:36] for r in fb], np.float32))
                self._grow(d["trq"], np.asarray([r[2][36:54] for r in fb], np.float32))
                c[f"fb_{tag}"] += n
            n = len(cm)
            if n:
                self._grow(d["ct"], np.asarray([r[1] for r in cm], np.uint64))
                self._grow(d["ctgt"], np.asarray([r[2][0:18] for r in cm], np.float32))
                self._grow(d["cspd"], np.asarray([r[2][18] for r in cm], np.float32))
                self._grow(d["ctrq"], np.asarray([r[2][19] for r in cm], np.float32))
                self._grow(d["cmode"], np.asarray([r[2][20] for r in cm], np.float32))
                c[f"cmd_{tag}"] += n
            hands[side] = ([], [])

        srcs = {"head": head}
        srcs.update(wrists)                      # key = wrist_left/wrist_right
        for cam, src in srcs.items():
            n = len(src.img_buf)
            if n:
                t_ds, j_ds = self.img_ds[cam]
                k0 = self._grow(t_ds, np.asarray(src.t_buf, np.uint64))
                j_ds.resize(k0 + n, axis=0)
                for i, b in enumerate(src.img_buf):
                    j_ds[k0 + i] = np.frombuffer(b, np.uint8)
                c[cam] += n
                src.t_buf = []
                src.img_buf = []
        self.f.flush()

    def close(self, status: dict, summary: dict):
        for k, v in status.items():
            self.f.attrs[f"status_{k}"] = str(v)
        for k, v in summary.items():
            self.f.attrs[k] = v
        self.f.attrs["complete"] = True
        self.f.close()


# --------------------------------------------------------------------------- #
# 环境自检(--check)
# --------------------------------------------------------------------------- #

def run_checks(args) -> int:
    print("=" * 66)
    print("R1 数据采集 · 环境自检(不录像)")
    print("=" * 66)
    rc = 0

    if os.path.exists(STATE_SHM_PATH):
        sz = os.path.getsize(STATE_SHM_PATH)
        if sz >= STATE_FULL.size:
            print(f"[状态SHM] OK  {sz}B(新桥全量布局)")
            fd = os.open(STATE_SHM_PATH, os.O_RDONLY)
            try:
                os.lseek(fd, 0, os.SEEK_SET)
                vals = STATE_FULL.unpack(os.read(fd, STATE_FULL.size))
                print(f"          seq={vals[-1]}  t_ns={vals[-2]}"
                      + ("  ← 长期不涨=桥没收到 state" if vals[-1] == 0 else ""))
            except (OSError, struct.error):
                print("          读取失败(桥可能正在启动?)")
            finally:
                os.close(fd)
        elif sz >= STATE_OLD.size:
            print(f"[状态SHM] 旧版 {sz}B(只有 q)—— 需重编译启动新桥才有 dq/tau")
            rc |= 1
        else:
            print(f"[状态SHM] 文件过小({sz}B)")
            rc |= 1
    else:
        print("[状态SHM] 不存在 —— r1_arm_json_bridge 没启动?")
        rc |= 1
    print("[指令SHM] " + ("存在" if os.path.exists(CMD_SHM_PATH) else "不存在(录不了 /cmd/arm)"))

    for side, path in RING_NAMES.items():
        rr = RingReader(side)
        if rr.valid:
            alive = rr.pid_alive()
            print(f"[手环{side.upper()}] 有写端 pid={rr.writer_pid}"
                  + ("(存活: GUI 手驱动在跑)" if alive else "(已死: GUI 下次启动自动重置)"))
        else:
            print(f"[手环{side.upper()}] 无环 —— GUI 手驱动未开;该集 /hand/{side} 为空")

    cams = find_icspring()
    if cams:
        print(f"[腕部相机] icspring: " + ", ".join(f"video{i}({n})" for i, n in cams))
    else:
        print("[腕部相机] 未找到 icspring;可用 --wrist-l/--wrist-r 指定")
        rc |= 1

    try:
        import h5py  # noqa: F401
        print("[h5py] OK")
    except ImportError:
        print("[h5py] 未安装 → 无法写 HDF5:pip install h5py")
        rc |= 1

    print("[头部相机] UDP 5001 需上电推流时才能验证(启动采集后看窗口状态,"
          "期间 GUI img 全景窗口必须关闭)")
    print("=" * 66)
    return 0 if rc == 0 else 1


# --------------------------------------------------------------------------- #
# 主流程
# --------------------------------------------------------------------------- #

def main():
    ap = argparse.ArgumentParser(description="R1 双臂双手+腕部/头部相机 数据采集")
    ap.add_argument("--out-dir", type=Path, default=ROOT / "recordings",
                    help=f"输出目录 (默认 {ROOT / 'recordings'})")
    ap.add_argument("--wrist-l", type=int, metavar="N",
                    help="左腕相机 /dev/videoN(默认: 两个 icspring 中 /dev 号小的)")
    ap.add_argument("--wrist-r", type=int, metavar="N",
                    help="右腕相机 /dev/videoN(默认: /dev 号大的)")
    ap.add_argument("--swap", action="store_true", help="左右腕部相机对调")
    ap.add_argument("--wrist-w", type=int, default=640,
                    help="腕部采集宽度(等比例,驱动不支持则用原生;默认 640)")
    ap.add_argument("--head-fps", type=float, default=15.0, help="头部抽帧率(默认 15)")
    ap.add_argument("--jpeg-q", type=int, default=55, help="JPEG 质量 0-100(默认 55)")
    ap.add_argument("--no-preview", action="store_true", help="无窗口,终端输入按键")
    ap.add_argument("--check", action="store_true", help="环境自检后退出")
    args = ap.parse_args()

    if args.check:
        sys.exit(run_checks(args))

    if not args.no_preview and "DISPLAY" not in os.environ:
        print("没有 DISPLAY,自动切换 --no-preview(终端按键)")
        args.no_preview = True

    try:
        import h5py  # noqa: F401
    except ImportError:
        print("缺少 h5py,无法写 HDF5。请先: pip install h5py")
        sys.exit(2)
    args.out_dir.mkdir(parents=True, exist_ok=True)

    # ---- 数据源 ----
    state = ArmReader()
    print(f"[arm] {state.desc}")

    rings = {}
    hands = {}
    status = {"head": "启动中", "wrist_left": "未开", "wrist_right": "未开"}
    for side in ("left", "right"):
        rings[side] = RingReader(side)
        hands[side] = ([], [])
        tag = side[0].upper()
        status[tag] = (f"写端pid={rings[side].writer_pid}" if rings[side].valid
                       else "GUI 手驱动未开(环不存在)")

    head = HeadCam(args, status)
    if head.proc is not None:
        print("[head] gst 解码进程已拉起,UDP 5001(常开,空闲也占着端口)")
    else:
        print("[head] 拉起 gst 失败(装了 gst-launch-1.0 吗?)—— 头部相机不可用;"
              "机器人推流时 UPD 5001 无人消费会溢出,建议退出排查")

    cams = find_icspring()
    idxs = sorted(i for i, _ in cams)
    li = args.wrist_l if args.wrist_l is not None else (idxs[0] if len(idxs) >= 1 else None)
    ri = args.wrist_r if args.wrist_r is not None else (idxs[1] if len(idxs) >= 2 else None)
    if args.swap:
        li, ri = ri, li
    if li is None and ri is None:
        print("[wrist] 没找到 icspring 腕部相机(可 --wrist-l/--wrist-r);只录臂/手/头部")
    wrists = {}
    for name, i in (("wrist_left", li), ("wrist_right", ri)):
        if i is None:
            continue
        cam = WristCam(name, i, args, status)
        if cam.open_():
            print(f"[{name}] video{i} {cam.w}x{cam.h}")
            wrists[name] = cam
        else:
            status[name] = f"video{i} 打不开(跳过)"

    # ---- 状态机 ----
    recording = False
    writer = None
    ep_path = None
    ep_t0 = 0.0
    ep_counter = 0
    last_flush = 0.0
    running = True

    def start_ep():
        nonlocal writer, ep_path, ep_t0, last_flush, recording
        p = _ep_path(args.out_dir)
        writer = EpisodeWriter(str(p), arms_full=state.full_mode)
        ep_path, ep_t0, last_flush = p, time.monotonic(), time.monotonic()
        for side in ("left", "right"):
            hands[side] = ([], [])
            rings[side]._next = rings[side]._head     # 只收开始后的新事件
            rings[side].dropped = 0
        head.t_buf, head.img_buf, head.last_saved = [], [], 0.0
        for cam in wrists.values():
            cam.t_buf, cam.img_buf = [], []
        recording = True
        print(f"[REC] 开始 → {p}")

    def finish_ep(cancel: bool):
        nonlocal writer, ep_path, recording, ep_counter
        if writer is None:
            return
        writer.flush_buffers(state, hands, head, wrists)
        secs = time.monotonic() - ep_t0
        counts = {k: v for k, v in writer.counts.items() if v}
        writer.close(status, {
            "episode_seconds": round(secs, 3),
            "sample_counts": str(counts),        # h5py attrs 不接受 dict → 字符串化
            "ring_dropped_L": rings["left"].dropped,
            "ring_dropped_R": rings["right"].dropped,
            "head_got_data": head.seen,
            "head_frames_total": head.nframes,
            "jpeg_quality": args.jpeg_q,
            "head_fps_target": args.head_fps,
        })
        ep_counter += 1
        print(f"[END] {'取消(文件删除)' if cancel else '已保存'} {ep_path} "
              f"{secs:.1f}s " + " ".join(f"{k}={v}" for k, v in sorted(counts.items())))
        if cancel:
            try:
                os.unlink(ep_path)
            except OSError:
                pass
        writer = None
        recording = False

    def on_key(key):
        nonlocal running
        if recording:
            if key in (32, 13, ord("s"), ord("S")):  # 空格/回车/s: 保存并停止
                finish_ep(cancel=False)
            elif key in (ord("c"), ord("C")):
                finish_ep(cancel=True)
            elif key in (ord("q"), ord("Q"), 27):
                finish_ep(cancel=False)
                running = False
        else:
            if key in (32, 13, ord("s"), ord("S")):
                start_ep()
            elif key in (ord("q"), ord("Q"), 27):
                running = False

    # ---- 输入通道 ----
    key_map = {" ": 32, "s": ord("s"), "c": ord("c"), "q": ord("q")}
    if args.no_preview:
        import queue
        import threading
        kq = queue.Queue()
        print("终端按键: [空格]开始/结束一集  [c]取消本集  [q]退出(输入后回车)")
        def _kb():
            while True:
                line = sys.stdin.readline()
                if not line:
                    return
                kq.put(key_map.get(line.strip().lower(), 0))
        threading.Thread(target=_kb, daemon=True).start()
    else:
        cv2.namedWindow("R1 数据采集", cv2.WINDOW_NORMAL)

    fps_cadence = 0.0
    print("按键: [空格]开始/结束一集  [c]取消本集  [q]退出")
    try:
        while running:
            now = time.monotonic()
            if now - fps_cadence > 0.005:          # 头部轮询节拍 5ms(读多少算多少)
                fps_cadence = now
                head.poll(recording, args.head_fps)
            state.poll(recording)
            for side, rr in rings.items():
                for ev in rr.drain(recording):
                    hands[side][0 if ev[0] == KIND_FB else 1].append(ev)
            for cam in wrists.values():
                cam.poll(recording)
            # 周期性落盘(缓冲 ≤1s)
            if recording and now - last_flush > 1.0:
                writer.flush_buffers(state, hands, head, wrists)
                last_flush = now
            if recording:
                secs = now - ep_t0
                rates = {k: v / secs for k, v in writer.counts.items()} if secs > 0 else {}
                status["_rec"] = (f"● REC {secs:5.1f}s arm={writer.counts['arm']}"
                                  f"({rates.get('arm', 0):.0f}/s) fbL={writer.counts['fb_L']}"
                                  f" fbR={writer.counts['fb_R']} head={writer.counts['head']}"
                                  f" wL={writer.counts['wrist_left']}"
                                  f" wR={writer.counts['wrist_right']}")
            else:
                status["_rec"] = "○ IDLE — [空格]开始录制"
            # 预览 / 按键
            if args.no_preview:
                try:
                    k = kq.get_nowait()
                    if k:
                        on_key(k)
                except queue.Empty:
                    pass
                time.sleep(0.002)                # 无预览时也别空转(仍 <500Hz)
            else:
                panels = []
                if head.last_frame is not None:
                    p = head.last_frame[1]
                    panels.append(cv2.resize(p, (320, 240)) if p.shape[1] != 320 else p)
                else:
                    panels.append(np.zeros((240, 320, 3), np.uint8))
                for name in ("wrist_left", "wrist_right"):
                    cam = wrists.get(name)
                    if cam is not None and cam._prev is not None:
                        p = cam._prev
                        panels.append(cv2.resize(p, (320, 240)) if p.shape[1] != 320 else p)
                    else:
                        panels.append(np.zeros((240, 320, 3), np.uint8))
                cv2.putText(panels[0], "head 5001", (6, 18), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, (0, 255, 0), 1)
                cv2.putText(panels[1], "wrist L", (6, 18), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, (0, 255, 0), 1)
                cv2.putText(panels[2], "wrist R", (6, 18), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, (0, 255, 0), 1)
                disp = np.hstack(panels)
                bar = disp.shape[0] - 26
                cv2.rectangle(disp, (0, bar), (disp.shape[1], disp.shape[0]),
                              (0, 0, 0), -1)
                cv2.putText(disp, status["_rec"], (8, bar + 19),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65,
                            (0, 0, 255) if recording else (0, 255, 0), 1)
                cv2.imshow("R1 数据采集", disp)
                k = cv2.waitKey(1) & 0xFF
                if k and k != 255:
                    on_key(k)
                try:                             # 用户点窗口 X 后属性查询会抛 cv2.error
                    vis = cv2.getWindowProperty("R1 数据采集", cv2.WND_PROP_VISIBLE)
                except cv2.error:
                    vis = 0
                if vis < 1:
                    print("预览窗口已关闭 → 退出")
                    running = False
                time.sleep(0.01)                 # imshow 循环限频(~100Hz 内)
    except KeyboardInterrupt:
        print("\nCtrl+C: 若在录则保存当前集后退出")
    finally:
        if recording and writer is not None:
            finish_ep(cancel=False)
        if not args.no_preview:
            cv2.destroyAllWindows()
        head.stop()
        for cam in wrists.values():
            cam.close()
        print(f"退出。共保存 {ep_counter} 集 → {args.out_dir.resolve()}/")


def _ep_path(out_dir: Path) -> Path:
    name = time.strftime("ep_%Y%m%d_%H%M%S")
    p = out_dir / f"{name}.h5"
    i = 1
    while p.exists():
        p = out_dir / f"{name}_{i}.h5"
        i += 1
    return p


if __name__ == "__main__":
    main()
