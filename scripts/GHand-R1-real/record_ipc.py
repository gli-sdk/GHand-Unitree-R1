#!/usr/bin/env python3
"""手部高速反馈 + 指令发布 —— 跨进程共享内存环形缓冲协议。

数据采集方案里,手的位置/速度/力矩反馈(约 1kHz)与位置/力矩指令,
由**写端进程**(GUI 里的 HandHardwareManager / 上电探针,二者都 import
hand_hardware.py)写入本模块定义的单写者环形缓冲;采集进程 record_episode.py
**只读**这些环 —— 它不能 import hand_hardware(会顶层 import pysoem/ghand SDK)。

格式(小端,字段 4/8 字节对齐):
  文件头 HEADER_BYTES=64B:
    0   char[8]   magic      b"R1GHFB01"
    8   u32       version    =1
    12  u32       joint_count =18
    16  u32       slot_bytes  =256
    20  u32       slot_count  =8192(单侧约 8s @1kHz)
    24  u64       writer_pid
    32  u64       created_mono_ns(写端创建时 monotonic 时钟;同机跨进程同基准)
    40  u64       head_seq   下一个待写序号(写端推进,读者以此为准)
    48  u64       reserved / 56 u64 reserved_pad(未来扩展,头总 64B)
  每个槽 256B:
    0   u32  kind   1=反馈 2=指令
    4   u32  reserved
    8   u64  t_ns   写端 time.monotonic_ns()
    16  60×f32 payload:
        反馈(kind=1):  f[0:18]  pos   弧度
                       f[18:36] vel   SDK 原始单位(待上电探针确认)
                       f[36:54] torque SDK 原始单位(同上)
                       f[54:60] 保留 0
        指令(kind=2):  f[0:18]  目标值,按关节: 位置模式=弧度, 力矩模式=SDK 力矩
                                (未指令的关节为 NaN —— 部分指令/预设只会命令若干关节)
                       f[18]    speed%(0-100)  f[19] torque%  f[20] mode
                                (1=位置控制 2=力矩控制)
                       f[21:60] 保留 0
  关节顺序: 按 GHand id 升序 idx = id - 1(0..17),与 hand_hardware 的
  JOINT_BASE_TO_GHAND_ID 值一致(1..18,待探针复核)。

写序保证: 先填槽、再推进 head_seq;x86 上 MAP_SHARED 存储顺序对读者可见,
读者按 head_seq 排他读取,最多落后一个完整环不会被撕裂。单进程内多线程
(GUI 主线程发指令 + 反馈回调线程)写同一环,由 writer 内部锁串行化。
"""
import os
import time
from typing import Optional

import numpy as np

MAGIC = b"R1GHFB01"
VERSION = 1
JOINT_COUNT = 18
SLOT_BYTES = 256
SLOT_COUNT = 8192
HEADER_BYTES = 64
PAYLOAD_FLOATS = 60          # (SLOT_BYTES - 16) // 4

KIND_FB = 1
KIND_CMD = 2
CMD_MODE_POS = 1.0
CMD_MODE_TORQUE = 2.0

_HDR = np.dtype([("magic", "S8"), ("version", "<u4"), ("joint_count", "<u4"),
                 ("slot_bytes", "<u4"), ("slot_count", "<u4"),
                 ("writer_pid", "<u8"), ("created_mono_ns", "<u8"),
                 ("head_seq", "<u8"), ("reserved", "<u8"), ("reserved_pad", "<u8")],
                align=False)
_SLOT = np.dtype([("kind", "<u4"), ("reserved", "<u4"), ("t_ns", "<u8"),
                  ("f", "<f4", (PAYLOAD_FLOATS,))], align=False)
assert _HDR.itemsize == HEADER_BYTES
assert _SLOT.itemsize == SLOT_BYTES

SHM_DIR = "/dev/shm"
RING_PATHS = {"left": os.path.join(SHM_DIR, "r1ghand_fb_L.bin"),
              "right": os.path.join(SHM_DIR, "r1ghand_fb_R.bin")}


def hand_ring_path(side: str) -> str:
    return RING_PATHS[side]


class _RingMap:
    """mmap → numpy 视图统一封装(64B 头 + 槽区)。"""

    def __init__(self, path: str, fd: int, size: int, write: bool):
        import mmap as _mmap
        access = _mmap.ACCESS_WRITE if write else _mmap.ACCESS_READ
        self.mm = _mmap.mmap(fd, size, access=access)
        self.mv = memoryview(self.mm)
        base = np.ndarray((size,), dtype="<u1", buffer=self.mv)
        if write:
            base.flags.writeable = True
        self.base = base
        self.hdr = base[:HEADER_BYTES].view(_HDR)
        n_slots = (size - HEADER_BYTES) // SLOT_BYTES
        self.slots = base[HEADER_BYTES:HEADER_BYTES + n_slots * SLOT_BYTES].view(_SLOT)

    def close(self):
        mm = self.mm
        self.mm = None
        self.mv = None
        self.base = None
        self.hdr = None
        self.slots = None
        if mm is not None:
            mm.close()


# --------------------------------------------------------------------------- #
# 写端(GUI / 探针进程用)
# --------------------------------------------------------------------------- #

class HandRingWriter:
    """单侧手反馈环写端。每个进程每侧一个实例(见 open_writer)。"""

    def __init__(self, side: str, joint_count: int = JOINT_COUNT,
                 slot_count: int = SLOT_COUNT, lock=None):
        import threading
        if side not in RING_PATHS:
            raise ValueError(f"unknown side {side!r}")
        self.side = side
        self.path = RING_PATHS[side]
        self.joint_count = joint_count
        self.slot_count = slot_count
        self._lock = lock if lock is not None else threading.RLock()

        total = HEADER_BYTES + SLOT_BYTES * slot_count
        fd = os.open(self.path, os.O_RDWR | os.O_CREAT, 0o666)
        try:
            os.ftruncate(fd, total)
            self._map = _RingMap(self.path, fd, total, write=True)
        finally:
            os.close(fd)

        hdr = self._map.hdr[0]
        prev_pid = int(hdr["writer_pid"]) if bytes(hdr["magic"]) == MAGIC else 0
        if prev_pid != os.getpid():
            if pid_alive(prev_pid):
                raise RuntimeError(
                    f"{self.path} 已被进程 {prev_pid} 写入(写端只能单进程单侧,"
                    f"勿同时开两个 GUI/探针);若确定该进程已死请手动删除该文件")
            # 上一写者进程已退出: 重置头与槽,防旧数据误读
            hdr["magic"] = MAGIC
            hdr["version"] = VERSION
            hdr["joint_count"] = joint_count
            hdr["slot_bytes"] = SLOT_BYTES
            hdr["slot_count"] = slot_count
            hdr["writer_pid"] = os.getpid()
            hdr["created_mono_ns"] = time.monotonic_ns()
            hdr["head_seq"] = 0
            self._map.base[HEADER_BYTES:] = 0

    def _store(self, kind: int, f: np.ndarray):
        with self._lock:
            hdr = self._map.hdr[0]
            seq = int(hdr["head_seq"])
            slot = self._map.slots[seq % self.slot_count]
            slot["kind"] = kind
            slot["reserved"] = 0
            slot["t_ns"] = time.monotonic_ns()
            slot["f"][:] = f            # 先写载荷
            hdr["head_seq"] = seq + 1   # 后推进: 读者排他按 seq 消费

    def write_feedback(self, pos_rad, vel, torque):
        """写一帧反馈。三个参数均为长度 18 的可迭代(float)。pos 为弧度,
        vel/torque 为 SDK 反馈原始值(单位待探针标定),按 idx=id-1 摆放。"""
        f = np.zeros(PAYLOAD_FLOATS, dtype="<f4")
        f[0:18] = np.asarray(pos_rad, dtype="<f4")
        f[18:36] = np.asarray(vel, dtype="<f4")
        f[36:54] = np.asarray(torque, dtype="<f4")
        self._store(KIND_FB, f)

    def write_command(self, cmd_vals, speed=100.0, torque=100.0,
                      mode: float = CMD_MODE_POS):
        """发布一帧指令。cmd_vals 长度 18: 位置模式=各关节目标弧度,
        力矩模式=各关节目标力矩;未指令关节放 NaN(由调用方填好)。"""
        arr = np.asarray(cmd_vals, dtype="<f4")
        if arr.shape != (18,):
            raise ValueError(f"cmd_vals 需 18 元素,实际 {arr.shape}")
        f = np.full(PAYLOAD_FLOATS, float("nan"), dtype="<f4")
        f[0:18] = arr
        f[18] = float(speed)
        f[19] = float(torque)
        f[20] = float(mode)
        self._store(KIND_CMD, f)

    def close(self):
        if self._map is not None:
            self._map.close()
            self._map = None


_writer_cache = {}


def open_writer(side: str, lock=None) -> HandRingWriter:
    """进程内每侧单例写端。lock 可传入外部锁与调用方线程串行化。"""
    w = _writer_cache.get(side)
    if w is None:
        w = HandRingWriter(side, lock=lock)
        _writer_cache[side] = w
    return w


def close_writer(side: str):
    w = _writer_cache.pop(side, None)
    if w is not None:
        w.close()


# --------------------------------------------------------------------------- #
# 读端(record_episode.py / 回放工具用)
# --------------------------------------------------------------------------- #

class HandRingReader:
    """单侧手反馈环只读端。valid=False 表示环还不存在(写端没启动)。"""

    def __init__(self, side: str):
        self.side = side
        self.path = RING_PATHS[side]
        self.valid = False
        self.joint_count = JOINT_COUNT
        self.slot_count = SLOT_COUNT
        self.writer_pid = 0
        self.writer_alive = False
        self.head_seq = 0
        self._next = 0          # 读者侧下一个待读序号
        self.dropped = 0        # 落后于环容量被覆盖的样本数
        self._map: Optional[_RingMap] = None
        if os.path.exists(self.path):
            try:
                size = os.path.getsize(self.path)
                if size >= HEADER_BYTES + SLOT_BYTES:
                    fd = os.open(self.path, os.O_RDONLY)
                    try:
                        self._map = _RingMap(self.path, fd, size, write=False)
                    finally:
                        os.close(fd)
                    hdr = self._map.hdr[0]
                    if bytes(hdr["magic"]) == MAGIC and int(hdr["version"]) == VERSION:
                        self.valid = True
                        self.joint_count = int(hdr["joint_count"])
                        self.slot_count = int(hdr["slot_count"])
                        self.writer_pid = int(hdr["writer_pid"])
                        self.head_seq = int(hdr["head_seq"])
                        self._next = self.head_seq
            except OSError:
                self.valid = False

    def refresh_head(self) -> int:
        """返回最新 head_seq(环不存在返回 -1)。"""
        if not self.valid or self._map is None:
            return -1
        self.head_seq = int(self._map.hdr[0]["head_seq"])
        self.writer_alive = pid_alive(self.writer_pid)
        return self.head_seq

    def drain(self):
        """拉取自上次 drain 以来的全部新事件。

        返回 (kinds u32[N], t_ns u64[N], f f32[Nx60]),按写序排列。
        读者落后于环容量而丢失的样本计入 self.dropped。
        """
        if not self.valid or self._map is None:
            return (np.zeros(0, "<u4"), np.zeros(0, "<u8"),
                    np.zeros((0, PAYLOAD_FLOATS), "<f4"))
        head = self.refresh_head()
        n = int(head - self._next)
        if n <= 0:
            return (np.zeros(0, "<u4"), np.zeros(0, "<u8"),
                    np.zeros((0, PAYLOAD_FLOATS), "<f4"))
        if n > self.slot_count:
            self.dropped += n - self.slot_count
            self._next = head - self.slot_count
            n = self.slot_count
        idx = (self._next + np.arange(n, dtype="<u8")) % self.slot_count
        slots = self._map.slots[idx]
        self._next = head
        return (np.ascontiguousarray(slots["kind"]),
                np.ascontiguousarray(slots["t_ns"]),
                np.ascontiguousarray(slots["f"]))

    def close(self):
        if self._map is not None:
            self._map.close()
            self._map = None


def pid_alive(pid: int) -> bool:
    if pid <= 0:
        return False
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


if __name__ == "__main__":
    # 自检: 同进程写→读环(不依赖任何硬件)
    print("record_ipc 自检 …")
    w = open_writer("left")
    r = HandRingReader("left")
    assert r.valid, "reader 应能看到 writer 创建的环"
    assert r.writer_pid == os.getpid()
    w.write_feedback([0.1] * 18, [0.0] * 18, [0.0] * 18)
    w.write_command([0.2] * 18, speed=60, torque=100, mode=CMD_MODE_POS)
    w.write_command([0.3] * 18, speed=30, torque=80, mode=CMD_MODE_TORQUE)
    kinds, ts, f = r.drain()
    assert len(kinds) == 3, f"应读到 3 条,实际 {len(kinds)}"
    assert list(kinds) == [KIND_FB, KIND_CMD, KIND_CMD]
    assert abs(float(f[0, 0]) - 0.1) < 1e-6
    assert abs(float(f[1, 18]) - 60.0) < 1e-6 and abs(float(f[2, 20]) - 2.0) < 1e-6
    kinds2, _, _ = r.drain()
    assert len(kinds2) == 0, "二次 drain 应为空"
    # 回绕: 写入超过环容量,读者应报 dropped
    for i in range(3 * SLOT_COUNT):
        w.write_feedback([float(i)] * 18, [0.0] * 18, [0.0] * 18)
    kinds3, ts3, f3 = r.drain()
    assert r.dropped >= 2 * SLOT_COUNT, f"应丢弃大量旧样本,实际 {r.dropped}"
    assert len(kinds3) == SLOT_COUNT, "末批应恰好一个环容量"
    r.close()
    close_writer("left")
    os.unlink(hand_ring_path("left"))
    print("OK")
