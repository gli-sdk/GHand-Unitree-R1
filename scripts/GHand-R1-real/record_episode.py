#!/usr/bin/env python3
"""R1 双臂双手 + 腕部/头部相机数据采集(独立进程,按键启停,每集一个 HDF5)。

数据源(全部只读,本进程不占用任何控制通道):
  臂状态   /dev/shm/r1ghand_bridge_state —— r1_arm_json_bridge.cpp 500Hz 写,
           **但该 SHM 是单槽快照不是队列**,本进程每轮只读到当时最新值 ——
           实采率 = 主循环帧率(no-preview ≈400Hz,带预览 ≈100Hz),不是 500Hz。
           q/dq/tau ×13;其中行 10/11/12 为头 pitch/头 yaw/腰 yaw,按采集方案
           不记录,只落前 10 个臂关节行(顺序见 ARM_JOINT_NAMES)。
           旧版桥只有 q[13](52B 前缀兼容)→ 自动降级,dq/tau 留空并写 attrs。
  臂指令   /dev/shm/r1ghand_bridge_shm —— GUI 发给桥的当前目标;
           write_counter 变化时记一条(q_target 只取前 10 行)。
           ⚠ 实测(2026-09-11): counter 是**保活心跳**而非"目标变了"标志 ——
           手不动时它仍 ~49Hz 递增,而 targets 一模一样。所以 cmd/arm 里会有
           大量重复行,它是"当前被按住的目标"的完整留痕,不是稀疏事件流。
           下游要事件流就按 q_target 去重(别按 counter)。
  手反馈   /dev/shm/r1ghand_fb_{L,R}.bin —— GUI(hand_hardware)写,本进程只读
           (协议见 record_ipc.py)。实测 ≈100 事件/s/手(2026-09-11 量得 96~98,
           与 SDK 回调节奏一致,不是注释里以前写的 1kHz)。pos 弧度;
           vel/torque 为 SDK 反馈原始单位,由上电探针 probe_feedback_fields.py
           校准后另行标注(静止时全 0 已确认为真值,不是字段没填)。
  腕部相机 两个 icspring USB 相机(/dev/videoN,自动识别: /dev 号大的=左,
           小的=右 —— 实机排线如此;可 --wrist-l/--wrist-r 指定或 --swap 对调)。
  头部相机 UDP 5001 RTP/H264 全景 —— gst-launch 解码,videoflip clockwise 后
           1280x720 BGR(管线同 hand_eye_calib/common.py StreamReader)。
           管道由**专用排空线程**持续读走,主循环落盘/渲染不再憋住 gst
           (憋住 = 内核 UDP 缓冲溢出丢包 = 花屏,运动时最明显)。
           注意: UDP 单播两个接收者随机投递,本进程运行期间 GUI 的 img 全景
           窗口必须保持关闭(GUI 控制窗口本体不受影响)。

按键(窗口聚焦直接按;终端输入后回车等效,两种模式通用):
  Space   开始录制;再按 = 暂停;暂停中再按 = 继续录同一集
  S       保存当前集(回 IDLE;录制中按 = 停止并保存)
  C       取消当前集(删除文件,不保存,回 IDLE)
  Q/ESC   退出(若有未结束的集,按取消处理 —— 想留着按 S 或 Ctrl+C)

暂停期间不追加任何数据(臂/手/相机全部停),继续时跳过暂停期间的样本,
各流时间戳仍是单调 monotonic_ns,断点直接表现为时间跳变 —— 离线按 t 对齐即可,
集合属性 paused_seconds 记录暂停总时长。集文件名用编号: ep_0001.h5、ep_0002.h5 …

写盘: 各流只往内存缓冲追加(时间戳统一为 monotonic 基准),主循环每 ~1s 批量写入
HDF5 并 flush;一集结束写根 attrs。中途崩溃最多丢最后 ~1s,文件仍合法可读。
"桥 t_ns 与本进程 monotonic_ns 同基"这条前提**启动时会实测一次**(见
timebase_skew_ns),差值写进根 attrs 的 bridge_t_skew_ns —— 差得离谱就说明
不是同一时钟源,离线按 t 对齐前必须先核对,别默认成立。

用法:
  python3 record_episode.py                 # 默认自动找两个 icspring 相机
  python3 record_episode.py --check         # 只做环境自检,不录像
  python3 record_episode.py --swap          # 左右腕部相机对调
  python3 record_episode.py --no-preview --out-dir /data/capture
  python3 record_episode.py --head-fps 15 --jpeg-q 55
  python3 record_episode.py --task put_cup_in_box   # 任务标签,写进每集 attrs

依赖: numpy cv2 h5py gst-launch-1.0(h5py 缺失: pip install h5py)。
约束: 本文件不 import hand_hardware(顶层依赖 pysoem/GHand SDK),与 GUI 手
驱动是两个进程,只经 record_ipc 共享内存环通信。
"""
import argparse
import json
import os
import re
import select
import signal
import struct
import subprocess
import sys
import threading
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

# 指令 SHM 布局 = 桥里 struct ShmData{int32 active; int32 write_counter; float targets[13];}
# 即 4+4+52 = 60B,**没有尾垫**(实测 /dev/shm/r1ghand_bridge_shm 就是 60B)。
# 别再写成 "<ii13f4x"(64B):os.read 永远读不满 64 → read_cmd_shm 一直返回 None,
# cmd/arm 会一路空到底(2026-09-11 实测踩过)。
CMD_SHM_PATH = "/dev/shm/r1ghand_bridge_shm"     # active|write_counter|targets[13]=60B
CMD_STRUCT = struct.Struct("<ii13f")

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

# 18 槽里真实存在的关节槽号(0-based),共 13 个。其余 5 个(id 5/9/12/15/18)是协议
# 空洞,反馈里恒 NaN —— 下游按列取数据前先按这个筛,别把空洞当关节。
HAND_VALID_SLOTS = [i for i, n in enumerate(HAND_SLOT_NAMES) if n]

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


def timebase_skew_ns(state: "ArmReader") -> "int | None":
    """桥的 t_ns 减本进程 monotonic_ns;同基(都是 CLOCK_MONOTONIC)应≈0。

    整套格式都建立在"各流 t 同基、离线按 t 对齐"这条前提上,但它从来没被
    验证过 —— 注释里只是假设。桥若跑在另一台机器/换了时钟源,差值会是秒级
    以上,那样对齐就全错了。启动时量一次写进 attrs;桥没在写则返回 None。
    """
    for _ in range(200):
        st = state.read_state_shm()
        if st is not None:
            return int(st[0]) - time.monotonic_ns()
        time.sleep(0.005)
    return None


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
        self.dead_at = 0.0                       # 断流时刻(monotonic);0=没断过
        self._last_poll = 0.0
        self._prev = None
        self.lock = threading.Lock()             # 护 t_buf/img_buf(与落盘线程互斥)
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
        """按 ~30fps 节拍取帧;有帧时 read 立即返回,不堵主循环。

        不每轮都 read: V4L2 空缓冲时 read 会阻塞到下一帧(~33ms),两路腕部
        相机串起来能把主循环拖到 ~15Hz,head gst 管道(默认 64KB)来不及
        排空 → UDP 5001 丢包、全景卡顿。"""
        if self.cap is None or self.dead:
            return
        now = time.monotonic()
        if now - self._last_poll < 1.0 / 30:
            return
        self._last_poll = now
        ok, frame = self.cap.read()
        if not ok or frame is None:
            # 断流后本路就永久停帧了 —— 记下时刻,收尾时写进 attrs,
            # 否则文件里只会看到腕部流"提前结束",没有任何原因。
            self.dead = True
            self.dead_at = now
            self.status[self.name] += " | 断流"
            return
        self.nframes += 1
        self._prev = frame                       # 预览用(只保留最新一帧)
        if recording:
            t_arrive = time.monotonic_ns()       # 记到达时刻(编码前)
            okj, jpg = cv2.imencode(".jpg", frame,
                                    [cv2.IMWRITE_JPEG_QUALITY, self.args.jpeg_q])
            if okj:
                b = jpg.tobytes()
                with self.lock:
                    self.t_buf.append(t_arrive)
                    self.img_buf.append(b)

    def close(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None


class HeadCam:
    """UDP 5001 全景: gst-launch 解码到 stdout,进程常开(启动即尝试)。

    **专用排空线程**: 解码后的帧走 stdout 管道进来(管道默认 64KB,即便请求
    4MB 也会被 fs.pipe-max-size=1MB 钳住 —— 装不下 2.7MB 的一帧),必须被
    持续读走。主循环另有 JPEG 编码/落盘/预览,任何一次停顿都会写满管道 →
    gst 阻塞 → udpsrc 内核缓冲(默认 208KB)溢出 → 丢 UDP 包 → H264 参考帧
    损坏 → 花屏(运动时码率大、包多,丢得更凶)。故"读+抽帧+编码"全放进本线程,
    主循环只取编码好的 JPEG —— GUI 用 autovideosink 同样是在 gst 自己的线程里
    连续消费,才不卡。
    gst 意外退出(端口占用/机器人停推)3s 后自动重启。
    """

    FRAME_BYTES = HEAD_W * HEAD_H * 3
    # buffer-size=8MB: 内核 SO_RCVBUF,需 net.core.rmem_max 放行(否则被静默
    # 钳到 rmem_max,默认 208KB)。排空线程已让 socket 少积压,这项是额外保险。
    PIPELINE = ["gst-launch-1.0", "-q",
                "udpsrc", f"port={HEAD_PORT}", "buffer-size=8388608", "!",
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
        self.last_frame = None                   # (t_mono_ns, BGR frame) 预览用
        self.seen = False
        self.nframes = 0
        self.recording = False                   # 主循环每轮回写,排空线程读
        self.lock = threading.Lock()             # 护 t_buf/img_buf(线程↔主循环)
        self.t_buf = []
        self.img_buf = []
        self._last_saved = 0.0
        self._last_relaunch = 0.0
        self._stop = False
        self._start()
        self._th = threading.Thread(target=self._drain_loop, daemon=True,
                                    name="head-drain")
        self._th.start()

    def _start(self):
        try:
            self.proc = subprocess.Popen(self.PIPELINE, stdout=subprocess.PIPE,
                                         stderr=subprocess.DEVNULL, bufsize=0,
                                         start_new_session=True)
            os.set_blocking(self.proc.stdout.fileno(), False)
            # 尽量放大 stdout 管道(默认 64KB)。无特权进程会被 fs.pipe-max-size
            # (=1MB)钳住,仍装不下 2.7MB 的一帧 —— 真正管用的是排空线程持续读走。
            try:
                import fcntl
                fcntl.fcntl(self.proc.stdout.fileno(), 1031, 4 << 20)  # F_SETPIPE_SZ
            except (ImportError, OSError):
                pass
            self._last_relaunch = time.monotonic()
            self.buf = b""
        except OSError:
            self.proc = None

    def _drain_loop(self):
        """持续读 gst stdout → 抽帧 → 刷预览槽;录制时按目标 fps 编码 JPEG。

        本线程只做这一件事,永不被主循环的落盘/渲染拖住 —— socket 一空,
        内核就不会丢包,全景不再花屏。"""
        while not self._stop:
            if self.proc is None:
                if time.monotonic() - self._last_relaunch > 3.0:
                    self._start()
                else:
                    time.sleep(0.05)
                continue
            if self.proc.poll() is not None:     # gst 已退出 → 等重启节拍
                self.proc = None
                continue
            try:
                r, _, _ = select.select([self.proc.stdout], [], [], 0.05)
            except (OSError, ValueError):
                self.proc = None
                continue
            if not r:
                continue
            try:
                chunk = os.read(self.proc.stdout.fileno(), 1 << 20)
            except OSError:
                self.proc = None
                continue
            if chunk is None:                    # 非阻塞 fd 暂无数据(select 假醒)
                continue
            if not chunk:                        # 管道 EOF(gst 退出)
                self.proc = None
                continue
            self.buf += chunk
            n = len(self.buf) // self.FRAME_BYTES
            if not n:
                continue
            frame = np.frombuffer(self.buf[(n - 1) * self.FRAME_BYTES
                                            :n * self.FRAME_BYTES],
                                  np.uint8).reshape(HEAD_H, HEAD_W, 3)
            self.buf = self.buf[n * self.FRAME_BYTES:]
            if self.warmup > 0:
                self.warmup -= 1
                continue                        # 跳过解码器头几帧
            t_ns = time.monotonic_ns()
            self.last_frame = (t_ns, frame)
            self.seen = True
            self.nframes += 1
            if self.nframes % 30 == 1:           # 状态文本 30 帧一刷
                self.status["head"] = (f"全景 {HEAD_W}x{HEAD_H} 流OK"
                                       f" ({self.nframes}帧)")
            if (self.recording
                    and (t_ns - self._last_saved) / 1e9 >= 1.0 / self.args.head_fps):
                self._last_saved = t_ns
                okj, jpg = cv2.imencode(".jpg", frame,
                                        [cv2.IMWRITE_JPEG_QUALITY, self.args.jpeg_q])
                if okj:
                    b = jpg.tobytes()
                    with self.lock:
                        self.t_buf.append(t_ns)
                        self.img_buf.append(b)
            if len(self.buf) > 4 * self.FRAME_BYTES:   # 兜底防残帧堆积
                self.buf = self.buf[-self.FRAME_BYTES:]

    def clear_buffers(self):
        """开新一集前清空缓冲(与排空线程互斥)。"""
        with self.lock:
            self.t_buf, self.img_buf = [], []
        self._last_saved = 0.0

    def stop(self):
        self._stop = True
        th = getattr(self, "_th", None)
        if th is not None and th.is_alive():
            th.join(timeout=1.0)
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

        # 臂状态(10 关节)。注意: 桥的状态 SHM 是**单槽快照**不是队列,主循环每轮
        # 读到的是"当时的最新值" —— 所以这里的采样率 = 主循环轮询率,不是桥的
        # 500Hz(no-preview ≈400Hz;带预览 ≈100Hz,帧率越慢差得越多)。要考究
        # 500Hz 得让桥开环形缓冲,没有就地升采样的办法。
        g = self.f.create_group("arm")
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
        g.attrs["note"] = ("write_counter 变化时记录当前目标快照。实测 counter 是"
                           "保活心跳(空闲时仍 ~49Hz 递增)而目标不变,故相邻行常"
                           "完全重复 —— 下游要稀疏事件流请按 q_target 去重")

        self.hand_ds = {}
        for side in ("left", "right"):
            g = self.f.create_group(f"hand/{side}")
            g.attrs["joint_names"] = [n if n else f"(无关节,槽{id_})"
                                      for id_, n in enumerate(HAND_SLOT_NAMES, start=1)]
            # 机器可读的"哪些列是真关节" —— joint_names 里的中文标注给人看,
            # 下游用这个筛列
            g.attrs["valid_slots"] = HAND_VALID_SLOTS
            g.attrs["slot_count"] = len(HAND_SLOT_NAMES)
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
            with src.lock:                       # head: 排空线程在写;腕部无争用
                t_list, img_list = src.t_buf, src.img_buf
                src.t_buf, src.img_buf = [], []
            n = len(img_list)
            if n:
                t_ds, j_ds = self.img_ds[cam]
                k0 = self._grow(t_ds, np.asarray(t_list, np.uint64))
                j_ds.resize(k0 + n, axis=0)
                # 整批一次切片赋值(h5py 批量转 vlen);逐帧赋值每帧 ~ms 级
                # Python 开销,每秒一批会卡住主循环 → 预览/全景周期性卡顿
                j_ds[k0:k0 + n] = [np.frombuffer(b, np.uint8) for b in img_list]
                c[cam] += n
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
                    help="左腕相机 /dev/videoN(默认: 两个 icspring 中 /dev 号大的)")
    ap.add_argument("--wrist-r", type=int, metavar="N",
                    help="右腕相机 /dev/videoN(默认: /dev 号小的)")
    ap.add_argument("--swap", action="store_true", help="左右腕部相机对调")
    ap.add_argument("--wrist-w", type=int, default=640,
                    help="腕部采集宽度(等比例,驱动不支持则用原生;默认 640)")
    ap.add_argument("--head-fps", type=float, default=15.0, help="头部抽帧率(默认 15)")
    ap.add_argument("--jpeg-q", type=int, default=55, help="JPEG 质量 0-100(默认 55)")
    ap.add_argument("--no-preview", action="store_true", help="无窗口,终端输入按键")
    ap.add_argument("--task", default="",
                    help="任务标签,写进每集根 attrs 的 task(如 put_cup_in_box)。"
                         "事后补不了,建议一定给")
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
    t_skew = timebase_skew_ns(state)             # 同基自检,写进每集 attrs
    if t_skew is None:
        print("[arm] 时钟基准自检: 桥没在写状态 SHM,跳过(各流 t 同基未验证)")
    elif abs(t_skew) > 1_000_000_000:
        print(f"[arm] 时钟基准自检: ⚠ 桥 t_ns 与本进程单调钟差 "
              f"{t_skew / 1e6:.1f}ms —— 可能不同基准,离线按 t 对齐前先核对!")
    else:
        print(f"[arm] 时钟基准自检: 与桥同基(差 {t_skew / 1e6:+.2f}ms)")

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
    if args.wrist_l is not None:
        li = args.wrist_l
    elif len(idxs) >= 2:
        li = idxs[1]                        # 实机排线: 左腕 = /dev 号大的
    else:
        li = idxs[0] if idxs else None
    if args.wrist_r is not None:
        ri = args.wrist_r
    else:
        ri = idxs[0] if len(idxs) >= 2 else None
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
    #   IDLE    writer is None
    #   REC     writer 存在 且 recording=True   —— 各流在追加
    #   PAUSED  writer 存在 且 recording=False  —— 集开着但不追加,等 s/c/q
    # 三个状态都只由 writer / recording 两个变量表达,无需额外状态位。
    recording = False
    writer = None
    ep_path = None
    ep_t0 = 0.0          # 本段(开始或上次继续)的起点
    ep_active = 0.0      # 已累计的录制秒数(不含暂停)
    paused_total = 0.0   # 本集暂停总时长
    ep_counter = 0
    last_flush = 0.0
    running = True

    def _reset_streams():
        """开录/继续前清一遍各流缓冲,丢掉暂停期间积压的旧样本。"""
        for side in ("left", "right"):
            hands[side] = ([], [])
            rings[side]._next = rings[side]._head     # 只收此刻之后的新事件
            rings[side].dropped = 0
        head.clear_buffers()
        for cam in wrists.values():
            cam.t_buf, cam.img_buf = [], []

    def start_ep():
        nonlocal writer, ep_path, ep_t0, ep_active, paused_total, last_flush, recording
        p = _ep_path(args.out_dir)
        writer = EpisodeWriter(str(p), arms_full=state.full_mode)
        # 开录时就写任务标签(而不是收尾时): 进程被硬杀时留下的残缺文件里也有它,
        # 而任务名是事后从数据里推不出来的信息。
        if args.task:
            writer.f.attrs["task"] = args.task
        ep_path = p
        ep_t0 = last_flush = time.monotonic()
        ep_active = paused_total = 0.0
        _reset_streams()
        recording = True
        print(f"[REC] 开始 → {p}  (Space=暂停, s/c/q 亦可直接结束)")

    def pause_ep():
        """暂停: 各流停追加,已进缓冲的先落盘,文件保持打开可继续。"""
        nonlocal recording, ep_active, last_flush
        if writer is None or not recording:
            return
        recording = False                        # 排空线程/ring/相机同步停
        head.recording = False
        writer.flush_buffers(state, hands, head, wrists)   # 暂停前先落干净
        ep_active += time.monotonic() - ep_t0
        last_flush = time.monotonic()
        print(f"[PAUSE] {ep_path.name} 已录 {ep_active:.1f}s —— "
              f"[Space]继续  [s]保存  [c]取消  [q]退出")

    def resume_ep():
        """继续同一集: 时间从暂停处接着走,暂停期间的样本不补。"""
        nonlocal recording, ep_t0, paused_total, last_flush
        if writer is None or recording:
            return
        now = time.monotonic()
        paused_total += now - ep_t0 - ep_active
        ep_t0 = last_flush = now
        _reset_streams()
        recording = True
        print(f"[REC] 继续 {ep_path.name} (已录 {ep_active:.1f}s)")

    def finish_ep(cancel: bool):
        nonlocal writer, ep_path, recording, ep_counter, ep_active, paused_total
        if writer is None:
            return
        head.recording = False                   # 先停排空线程的追加,再收尾落盘
        writer.flush_buffers(state, hands, head, wrists)
        # 录制中的秒数: 已累计的 + 若还在录则本段时长(暂停时不加)
        secs = ep_active + (time.monotonic() - ep_t0 if recording else 0.0)
        counts = {k: v for k, v in writer.counts.items() if v}
        # 相机元信息: 实际分辨率/设备号/是否中途断流。分辨率是 v4l2 实测的,命令行
        # 参数猜不出来;断流若不记,文件里只会看到某路"提前结束"而没有原因。
        # dead_at_ns 与 images/*/t 同基准(monotonic_ns),可直接比对是哪一刻断的。
        cam_info = {"head": {"w": HEAD_W, "h": HEAD_H, "src": f"udp:{HEAD_PORT}",
                             "dead": not head.seen}}
        for name in ("wrist_left", "wrist_right"):
            cam = wrists.get(name)
            if cam is None:                      # 没找到/没打开
                cam_info[name] = {"w": 0, "h": 0, "dead": True,
                                  "reason": status.get(name, "未启用")}
            else:
                cam_info[name] = {"w": cam.w, "h": cam.h, "dev": f"video{cam.index}",
                                  "dead": cam.dead,
                                  "dead_at_ns": int(cam.dead_at * 1e9) if cam.dead else 0}
        writer.close(status, {
            "episode_seconds": round(secs, 3),
            "paused_seconds": round(paused_total, 3),
            # h5py attrs 不接受 dict → JSON 串(比 str(dict) 稳,下游能直接 loads)
            "sample_counts": json.dumps(counts),
            "camera_info": json.dumps(cam_info, ensure_ascii=False),
            "bridge_t_skew_ns": -1 if t_skew is None else t_skew,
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
        ep_active = paused_total = 0.0

    def on_key(key):
        nonlocal running
        if key in (32, 13):                      # 空格/回车: 开始 / 暂停 / 继续
            if writer is None:
                start_ep()
            elif recording:
                pause_ep()
            else:
                resume_ep()
        elif key in (ord("s"), ord("S")):        # 保存(录制中 = 停下并保存)
            if writer is not None:
                finish_ep(cancel=False)
        elif key in (ord("c"), ord("C")):        # 取消(删掉当前集)
            if writer is not None:
                finish_ep(cancel=True)
        elif key in (ord("q"), ord("Q"), 27):    # 退出
            if writer is not None:               # 未结束的集按取消处理
                print(f"[END] q: {ep_path.name} 未保存,按取消处理"
                      f"(想留着先按 s 保存,或终端 Ctrl+C 保存退出)")
                finish_ep(cancel=True)
            running = False

    # ---- 输入通道 ----
    key_map = {"s": ord("s"), "c": ord("c"), "q": ord("q")}
    import queue
    import threading
    kq = queue.Queue()                    # 终端按键通道(窗口模式也开着,兜底)
    kb_started = False

    def _kb():
        while True:
            line = sys.stdin.readline()
            if not line:                  # stdin 关了/EOF → 线程退出,只剩窗口按键
                return
            s = line.strip().lower()
            # 空行(直接回车,或"空格+回车")按空格处理 —— 空格是最常用的键,
            # 而 strip() 会把它吃成空串,故单独兜一下;其余不认识的键给 0(忽略)。
            kq.put(key_map.get(s, 32 if not s else 0))

    def start_terminal_keys():
        """幂等: 起一次按键读线程即可(窗口模式启动时/退回时各会调一次)。"""
        nonlocal kb_started
        if kb_started:
            return
        kb_started = True
        print("终端按键已启用: [空格]开始/暂停/继续  [s]保存  [c]取消  [q]退出"
              "(输入后回车)")
        threading.Thread(target=_kb, daemon=True).start()

    if args.no_preview:
        start_terminal_keys()
    else:
        cv2.namedWindow("R1 Data Capture", cv2.WINDOW_NORMAL)   # 标题只用 ASCII: 本机显示环境渲染中文会出乱码
        preview_live = True
        start_terminal_keys()   # 窗口失焦/焦点不明时,终端输入按键同样生效

    panel_cache = {}        # 相机名 -> (帧id, 320x240 面板): 帧没换就复用,省掉每循环 resize
    def panel_for(key, frame_id, frame):
        hit = panel_cache.get(key)
        if hit is not None and hit[0] == frame_id:
            return hit[1]
        p = cv2.resize(frame, (320, 240)) if frame.shape[1] != 320 else frame
        panel_cache[key] = (frame_id, p)
        return p
    print("按键: 窗口聚焦直接按 [空格]开始/暂停/继续  [s]保存  [c]取消  [q]退出;"
          "终端输入后回车等效")
    try:
        while running:
            now = time.monotonic()
            head.recording = recording             # 排空线程据此开关 JPEG 编码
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
                secs = ep_active + (now - ep_t0)
                rates = {k: v / secs for k, v in writer.counts.items()} if secs > 0 else {}
                status["_rec"] = (f"REC {secs:5.1f}s arm={writer.counts['arm']}"
                                  f"({rates.get('arm', 0):.0f}/s) fbL={writer.counts['fb_L']}"
                                  f" fbR={writer.counts['fb_R']} head={writer.counts['head']}"
                                  f" wL={writer.counts['wrist_left']}"
                                  f" wR={writer.counts['wrist_right']}"
                                  f"  [Space] pause")
            elif writer is not None:
                status["_rec"] = (f"PAUSE {ep_active:5.1f}s {ep_path.name}"
                                  f"  [Space] resume  [s] save  [c] cancel  [q] quit")
            else:
                status["_rec"] = "IDLE - [Space] record  [q] quit"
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
                lf = head.last_frame           # 元组整体取一次(线程在换新帧)
                if lf is not None:
                    panels.append(panel_for("head", lf[0], lf[1]))
                else:
                    panels.append(np.zeros((240, 320, 3), np.uint8))
                for name in ("wrist_left", "wrist_right"):
                    cam = wrists.get(name)
                    if cam is not None and cam._prev is not None:
                        panels.append(panel_for(name, cam.nframes, cam._prev))
                    else:
                        panels.append(np.zeros((240, 320, 3), np.uint8))
                disp = np.hstack(panels)
                cv2.putText(disp, "head 5001", (6, 18), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, (0, 255, 0), 1)
                cv2.putText(disp, "wrist L", (326, 18), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, (0, 255, 0), 1)
                cv2.putText(disp, "wrist R", (646, 18), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, (0, 255, 0), 1)
                bar = disp.shape[0] - 26
                cv2.rectangle(disp, (0, bar), (disp.shape[1], disp.shape[0]),
                              (0, 0, 0), -1)
                # 状态色: 录制红 / 暂停黄 / 空闲绿(putText 只吃 ASCII,文本别放中文)
                bar_color = ((0, 0, 255) if recording
                             else (0, 215, 255) if writer is not None else (0, 255, 0))
                cv2.putText(disp, status["_rec"], (8, bar + 19),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65, bar_color, 1)
                if preview_live:
                    try:
                        cv2.imshow("R1 Data Capture", disp)
                    except cv2.error:
                        # 窗口被销毁/显示环境异常 → 不再渲染,退回终端按键继续录
                        preview_live = False
                        print("预览窗口不可用 → 退回终端按键(空格/s/c/q)")
                        start_terminal_keys()
                k = cv2.waitKey(1) & 0xFF
                if k and k != 255:
                    on_key(k)
                try:                             # 终端按键(窗口失焦/已关时兜底)
                    k = kq.get_nowait()
                    if k:
                        on_key(k)
                except queue.Empty:
                    pass
                time.sleep(0.01)                 # imshow 循环限频(~100Hz 内)
    except KeyboardInterrupt:
        print("\nCtrl+C: 若还有未结束的集(录制中/暂停)则保存后退出")
    finally:
        if writer is not None:               # 录制中或暂停中: Ctrl+C/异常都保存
            finish_ep(cancel=False)
        if not args.no_preview:
            cv2.destroyAllWindows()
        head.stop()
        for cam in wrists.values():
            cam.close()
        print(f"退出。共保存 {ep_counter} 集 → {args.out_dir.resolve()}/")


def _ep_path(out_dir: Path) -> Path:
    """下一个集编号: 扫描目录里已有的 ep_<数字>.h5,取最大值 +1。

    编号而非时间戳 —— 名字短、顺序即采集顺序、下游脚本好排序。已有的
    非编号文件(旧时间戳名)不参与计数,也不会被覆盖。
    """
    n = 0
    for p in out_dir.glob("ep_*.h5"):
        m = re.fullmatch(r"ep_(\d+)", p.stem)
        if m:
            n = max(n, int(m.group(1)))
    while True:
        n += 1
        p = out_dir / f"ep_{n:04d}.h5"
        if not p.exists():                   # 并发写入/手动放文件时兜底
            return p


if __name__ == "__main__":
    main()
