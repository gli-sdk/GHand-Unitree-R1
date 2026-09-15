#!/usr/bin/env python3
"""R1 + GHand5 错误分析模块（GUI「错误分析」窗口的核心，独立可运行）。

数据来源：
  1) R1 机器人：C++ 桥 r1_arm_json_bridge.cpp 写出的诊断共享内存
     /r1ghand_bridge_diag（568B：头部 8B + 35 个电机槽 x16B）。
     布局与桥内 DiagShm/DiagSlot 一一对应（本文件与桥内的 struct 是
     两处常量，改动需同步）：
        头部 '<IB3x': seq u32（每拍自增，新鲜度心跳）+ mode_machine u8 + pad3
        电机槽 '<IB3x2hf'（槽序号 = DDS motor_state() 下标）:
            motorstate u32（故障位图，位定义未公开 → 原样十六进制展示）
            mode u8 / pad3 / temperature i16x2 / vol f32
     旧版桥不创建该文件 → 缺文件/尺寸不对时给出重建提示。
  2) 灵巧手：GHand EtherCAT 主站由 GUI 进程独占，本模块不 import GHand，
     手部状态通过构造参数 hand_status_cb(side) -> dict | None 注入
     （GUI 传入 HandHardwareManager.get_hand_status）。
     快照 dict: {"state","error","temperature"（手级 int）+ "joints"
     （base 关节名 -> (state, error)）+ "ts"（time.monotonic()）}。

用法：
  python3 error_analyzer.py             # 持续监视（Ctrl-C 退出，机器人-only）
  python3 error_analyzer.py --once      # 单次快照；有活动故障时退出码 1
  python3 error_analyzer.py --diag /r1ghand_diag_test   # 覆盖诊断 shm 名（故障注入测试用）
  python3 error_analyzer.py --poll 1.0 --heartbeat 30.0

GUI 集成（control_r1ghand_gui_direct.py）：
  analyzer = ErrorAnalyzer(hand_status_cb=...) → start() 后，
  after(500) 循环调 drain() 取 (line, tag) 渲染到 Toplevel 的 tk.Text。
"""
from __future__ import annotations

import argparse
import mmap
import os
import queue
import struct
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

try:
    PACKAGE_ROOT = Path(__file__).resolve().parents[2]
    if str(PACKAGE_ROOT) not in sys.path:
        sys.path.insert(0, str(PACKAGE_ROOT))
    from config import load_config
    _CFG = load_config()
    DEFAULT_DIAG_NAME = _CFG.hardware.shm.diag_name
    DEFAULT_DIAG_SIZE = _CFG.hardware.shm.diag_size
except Exception:   # 独立拷贝运行/缺 yaml 时退回内置默认
    DEFAULT_DIAG_NAME = "/r1ghand_bridge_diag"
    DEFAULT_DIAG_SIZE = 568

# ---- 诊断 shm 布局（与 r1_arm_json_bridge.cpp 的 DiagShm/DiagSlot 一致）----
DIAG_HEADER_FMT = "<IB3x"          # seq u32 + mode_machine u8 + pad3 = 8B
DIAG_SLOT_FMT = "<IB3x2hf"         # motorstate u32 + mode u8 + pad3 + temp i16x2 + vol f32 = 16B
DIAG_HEADER_SIZE = 8
DIAG_SLOT_SIZE = 16
NUM_IDL_SLOTS = 35
EXPECTED_DIAG_SIZE = 568           # 8 + 35*16

# 桥实际下发使能的 13 个关节（与 r1_arm_json_bridge.cpp 的 DDS_IDX 一致；
# 若桥接管腿部需同步更新）。mode==0 未使能告警仅限这些槽——
# 腿(0-11)/腰横滚(12)不由本桥控制，反馈 mode 恒 0，全量检查会产生虚假告警。
COMMANDED_SLOTS = frozenset({15, 16, 17, 18, 19, 22, 23, 24, 25, 26, 29, 30, 13})
# R1 真实存在的 27 个电机槽；14/20/21/27/28/31-34 未使用（空槽数据无意义，忽略）
REAL_SLOTS = frozenset(set(range(0, 12)) | {12, 13} | set(range(15, 20))
                       | set(range(22, 27)) | {29, 30})

# 电机槽号 -> 中文名（27 个真实电机，按 r1_ankle_swing_example.cpp 的 joint_idx_in_idl）
SLOT_NAMES = {
    0: "左髋俯仰", 1: "左髋横滚", 2: "左髋偏航", 3: "左膝", 4: "左踝俯仰", 5: "左踝横滚",
    6: "右髋俯仰", 7: "右髋横滚", 8: "右髋偏航", 9: "右膝", 10: "右踝俯仰", 11: "右踝横滚",
    12: "腰部横滚", 13: "腰部偏航",
    15: "左肩俯仰", 16: "左肩横滚", 17: "左肩偏航", 18: "左肘", 19: "左腕横滚",
    22: "右肩俯仰", 23: "右肩横滚", 24: "右肩偏航", 25: "右肘", 26: "右腕横滚",
    29: "头部俯仰", 30: "头部偏航",
}

# R1 电机温度阈值（°C，经验默认值，可调；读数 <=0 视为无传感器跳过）。
# Unitree 关节电机绕组/驱动器过热保护常见区间约 80-90°C，75°C 告警留提前量。
R1_TEMP_WARN, R1_TEMP_FAULT = 75, 90
# 手部温度阈值（°C，经验默认值，可调；手部电机小、贴近人手，取更保守的值）
HAND_TEMP_WARN, HAND_TEMP_FAULT = 50, 60

STALE_TIMEOUT = 5.0                 # 诊断数据停更判定（秒）

MODE_MACHINE_NAMES = {0: "PR(串联)", 1: "AB(并联)"}

# ---- GHand State/ErrorCode 中文（与 GHand-Python-SDK-V2.0.2/src/ghand/types.py 一致）----
GHAND_STATE_NAMES = {
    0: "已停止", 1: "运行中", 2: "异常运行", 3: "保护性停止",
}
GHAND_ERROR_NAMES = {
    0: "正常",
    1: "电机硬件过流", 2: "电机软件过流", 3: "电机母线过流", 4: "电机缺相",
    5: "电机堵转", 6: "电机驱动器过温", 7: "电机通信错误",
    11: "关节冲突", 12: "指尖冲突",
    21: "低温", 22: "高温", 23: "低电压", 24: "高电压",
    31: "触觉传感器错误",
    101: "参数错误", 102: "超时",
    201: "未知错误",
}
GHAND_JOINT_NAMES = {
    "thumb_mcp": "拇指MCP", "thumb_tmc_fe": "拇指TMC屈伸", "thumb_tmc_aa": "拇指TMC外展",
    "thumb_tmc_ps": "拇指TMC对掌",
    "index_pip": "食指PIP", "index_mcp": "食指MCP", "ff_mcp_aa": "食指MCP外展",
    "middle_pip": "中指PIP", "middle_mcp": "中指MCP",
    "ring_pip": "无名指PIP", "ring_mcp": "无名指MCP",
    "little_pip": "小指PIP", "little_mcp": "小指MCP",
}
SIDE_NAMES = {"left": "左手", "right": "右手"}


def ghand_state_text(state) -> str:
    """SDK 分析方法（types.py State）：状态码 → 中文(码值)。"""
    try:
        s = int(state)
    except (TypeError, ValueError):
        s = state
    return f"{GHAND_STATE_NAMES.get(s, '未知')}({s})"


def ghand_error_text(err) -> str:
    """SDK 分析方法（types.py ErrorCode）：错误码 → 中文(码值)。"""
    try:
        e = int(err)
    except (TypeError, ValueError):
        e = err
    return f"{GHAND_ERROR_NAMES.get(e, '未知错误')}({e})"


# 桥重建提示（旧版桥不创建 diag shm）
BRIDGE_REBUILD_HINT = (
    "请重建并重启桥: bash ~/R1Ghand/scripts/GHand-R1-real/build_r1_bridges.sh "
    "/home/gl/unitree_sdk2-main，然后 pkill -f r1_arm_json_bridge 后重新启动"
)


def _temp_bin(t: int, warn: int, fault: int) -> int:
    """温度分档：0 无传感器/无效，1 正常，2 告警，3 故障。"""
    if t <= 0:
        return 0
    if t >= fault:
        return 3
    if t >= warn:
        return 2
    return 1


def _now_text() -> str:
    return time.strftime("%H:%M:%S")


@dataclass(frozen=True)
class SlotInfo:
    motorstate: int
    mode: int
    t0: int
    t1: int
    vol: float


class ErrorAnalyzer:
    """后台线程轮询机器人诊断 shm + 注入的手部状态，转变检测去重后发中文消息。

    消息经 queue.Queue 消费（GUI 用 after() 轮询 drain()；独立 CLI 用主线程 drain）。
    tag 取值: fault/warn/recover/info/op/heartbeat（GUI 渲染颜色用）。
    """

    def __init__(self, *, poll_interval: float = 1.0, heartbeat_interval: float = 30.0,
                 diag_name: str | None = None, diag_size: int | None = None,
                 hand_status_cb=None, stale_timeout: float = STALE_TIMEOUT):
        self._poll_interval = poll_interval
        self._heartbeat_interval = heartbeat_interval
        self._diag_name = diag_name or DEFAULT_DIAG_NAME
        self._diag_size = diag_size or DEFAULT_DIAG_SIZE
        self._hand_status_cb = hand_status_cb
        self._stale_timeout = stale_timeout
        self._q: queue.Queue = queue.Queue()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._mm: mmap.mmap | None = None

        # 机器人侧状态
        self._prev_slots: dict[int, tuple[int, int, int]] = {}   # 槽 -> (motorstate, mode, 温度分档)
        self._prev_mode_machine: int | None = None
        self._last_seq: int | None = None
        self._last_seq_ts: float = 0.0
        self._stale_reported = False
        self._open_fail_reported = False

        # 手部侧状态
        self._prev_hands: dict[str, dict | None] = {"left": None, "right": None}
        self._hand_ever: set[str] = set()
        self._hand_stale_reported: dict[str, bool] = {"left": False, "right": False}
        self._hand_disconnected: dict[str, bool] = {"left": False, "right": False}
        self._hand_hint_reported = False

        self._active_faults = 0
        self._hand_active_faults = 0
        self._last_heartbeat = 0.0

    # ---- 生命周期 ----
    def start(self) -> None:
        """打开 diag shm（只读、不带 O_CREAT——只有桥创建它）并启动分析线程。"""
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._try_open_diag()
        self._thread = threading.Thread(target=self._run, name="error-analyzer", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._mm is not None:
            try:
                self._mm.close()
            except Exception:
                pass
            self._mm = None

    def emit(self, line: str, tag: str = "op") -> None:
        """GUI 侧操作类消息入口（如「清除手部故障」结果）。"""
        self._q.put((line, tag))

    def drain(self, max_items: int = 200) -> list[tuple[str, str]]:
        items: list[tuple[str, str]] = []
        for _ in range(max_items):
            try:
                items.append(self._q.get_nowait())
            except queue.Empty:
                break
        return items

    def once(self) -> tuple[list[tuple[str, str]], int]:
        """单次快照（不起线程）：返回 (消息列表, 活动故障数)。"""
        self._try_open_diag()
        self._poll_once()
        return self.drain(1000), self._active_faults

    # ---- 内部：shm ----
    def _try_open_diag(self) -> None:
        if self._mm is not None:
            return
        path = "/dev/shm" + self._diag_name
        try:
            fd = os.open(path, os.O_RDONLY)
        except FileNotFoundError:
            return
        try:
            st = os.fstat(fd)
            if st.st_size < self._diag_size:
                os.close(fd)
                self._open_fail_reported = False   # 尺寸异常每次轮询都提示，直到修好
                return
            self._mm = mmap.mmap(fd, self._diag_size, mmap.MAP_SHARED, mmap.PROT_READ)
        finally:
            try:
                os.close(fd)
            except OSError:
                pass

    def _read_robot(self) -> dict | None:
        """读诊断 shm；失败返回 None（调用方负责提示）。"""
        if self._mm is None:
            return None
        try:
            self._mm.seek(0)
            raw = self._mm.read(self._diag_size)
        except (ValueError, OSError):
            return None
        if len(raw) < self._diag_size:
            return None
        seq, mode_machine = struct.unpack_from(DIAG_HEADER_FMT, raw, 0)
        slots: dict[int, SlotInfo] = {}
        for i in range(NUM_IDL_SLOTS):
            ms, mode, t0, t1, vol = struct.unpack_from(
                DIAG_SLOT_FMT, raw, DIAG_HEADER_SIZE + i * DIAG_SLOT_SIZE)
            slots[i] = SlotInfo(motorstate=ms, mode=mode, t0=t0, t1=t1, vol=vol)
        return {"seq": seq, "mode_machine": mode_machine, "slots": slots}

    # ---- 内部：主循环 ----
    def _run(self) -> None:
        while not self._stop.wait(self._poll_interval):
            try:
                self._poll_once()
            except Exception as exc:   # 分析线程永不因单拍异常退出
                self._q.put((f"{_now_text()} 【内部错误】分析线程异常: {exc}", "warn"))

    def _poll_once(self) -> None:
        robot_faults = self._analyze_robot()
        self._analyze_hands()
        self._active_faults = robot_faults + self._hand_active_faults
        now = time.monotonic()
        if now - self._last_heartbeat >= self._heartbeat_interval:
            self._last_heartbeat = now
            self._heartbeat()

    # ---- 机器人分析 ----
    def _analyze_robot(self) -> int:
        if self._mm is None:
            self._try_open_diag()
            if self._mm is None and not self._open_fail_reported:
                self._open_fail_reported = True
                self._q.put((f"{_now_text()} 【R1·信息】未找到诊断共享内存 "
                             f"/dev/shm{self._diag_name} — 桥为旧版或未运行。{BRIDGE_REBUILD_HINT}",
                             "info"))
            return 0
        if self._open_fail_reported:
            self._open_fail_reported = False
            self._q.put((f"{_now_text()} 【R1·恢复】已找到诊断共享内存，开始分析。", "recover"))

        snap = self._read_robot()
        if snap is None:
            return 0
        now = time.monotonic()
        seq = snap["seq"]
        if self._last_seq is None:
            self._last_seq = seq
            self._last_seq_ts = now
        elif seq != self._last_seq:
            if self._stale_reported:
                self._stale_reported = False
                self._q.put((f"{_now_text()} 【R1·恢复】诊断数据已恢复更新。", "recover"))
            self._last_seq = seq
            self._last_seq_ts = now
        elif now - self._last_seq_ts > self._stale_timeout and not self._stale_reported:
            self._stale_reported = True
            self._q.put((f"{_now_text()} 【R1·警告】诊断数据停更 "
                         f"{now - self._last_seq_ts:.0f} 秒（桥已退出？）。", "warn"))

        # 模式机切换
        mm = snap["mode_machine"]
        if self._prev_mode_machine is not None and mm != self._prev_mode_machine:
            self._q.put((f"{_now_text()} 【R1·信息】模式机切换: "
                         f"{MODE_MACHINE_NAMES.get(self._prev_mode_machine, self._prev_mode_machine)}"
                         f" → {MODE_MACHINE_NAMES.get(mm, mm)}", "info"))
        self._prev_mode_machine = mm

        # 逐槽对比（只关心 27 个真实电机槽）
        faults = 0
        for i in sorted(REAL_SLOTS):
            si = snap["slots"][i]
            name = SLOT_NAMES.get(i, f"槽{i}")
            tmax = max(si.t0, si.t1)
            tbin = _temp_bin(tmax, R1_TEMP_WARN, R1_TEMP_FAULT)
            key = (si.motorstate, si.mode, tbin)
            if i not in self._prev_slots:
                if si.motorstate:
                    self._q.put((f"{_now_text()} 【R1·故障】{name}电机 (DDS槽{i}): "
                                 f"motorstate=0x{si.motorstate:08X}"
                                 f"（位定义未公开，请对照厂家固件文档）", "fault"))
                elif i in COMMANDED_SLOTS and si.mode == 0:
                    self._q.put((f"{_now_text()} 【R1·警告】{name}电机 (DDS槽{i}): "
                                 f"mode=0 未使能（该关节未获使能指令）", "warn"))
                if tbin == 3:
                    self._q.put((f"{_now_text()} 【R1·故障】{name}电机 (DDS槽{i}): "
                                 f"温度 {tmax}°C ≥ {R1_TEMP_FAULT}°C 故障阈值", "fault"))
                elif tbin == 2:
                    self._q.put((f"{_now_text()} 【R1·警告】{name}电机 (DDS槽{i}): "
                                 f"温度 {tmax}°C ≥ {R1_TEMP_WARN}°C 告警阈值", "warn"))
            else:
                p_ms, p_mode, p_tbin = self._prev_slots[i]
                if si.motorstate != p_ms:
                    if si.motorstate:
                        self._q.put((f"{_now_text()} 【R1·故障】{name}电机 (DDS槽{i}): "
                                     f"motorstate=0x{si.motorstate:08X}"
                                     f"（位定义未公开，请对照厂家固件文档）", "fault"))
                    else:
                        self._q.put((f"{_now_text()} 【R1·恢复】{name}电机 (DDS槽{i}): "
                                     f"motorstate 已清零", "recover"))
                if i in COMMANDED_SLOTS and si.mode != p_mode:
                    if si.mode == 0:
                        self._q.put((f"{_now_text()} 【R1·警告】{name}电机 (DDS槽{i}): "
                                     f"mode=0 未使能（该关节未获使能指令）", "warn"))
                    else:
                        self._q.put((f"{_now_text()} 【R1·恢复】{name}电机 (DDS槽{i}): "
                                     f"mode=1 已恢复使能", "recover"))
                if tbin != p_tbin:
                    if tbin >= 2:
                        tag = "fault" if tbin == 3 else "warn"
                        thr = R1_TEMP_FAULT if tbin == 3 else R1_TEMP_WARN
                        self._q.put((f"{_now_text()} 【R1·{'故障' if tbin == 3 else '警告'}】"
                                     f"{name}电机 (DDS槽{i}): 温度 {tmax}°C ≥ {thr}°C "
                                     f"{'故障' if tbin == 3 else '告警'}阈值", tag))
                    elif p_tbin >= 2:
                        self._q.put((f"{_now_text()} 【R1·恢复】{name}电机 (DDS槽{i}): "
                                     f"温度已回落（{tmax}°C）", "recover"))
            if si.motorstate:
                faults += 1
            if tbin == 3:
                faults += 1
            self._prev_slots[i] = key
        return faults

    # ---- 手部分析 ----
    def _analyze_hands(self) -> None:
        self._hand_active_faults = 0
        if self._hand_status_cb is None:
            if not self._hand_hint_reported:
                self._hand_hint_reported = True
                self._q.put((f"{_now_text()} 【提示】手部分析不可用：灵巧手 EtherCAT 主站"
                             f"由 GUI 进程独占，请在 GUI 的「错误分析」窗口查看手部状态。",
                             "info"))
            return
        for side in ("left", "right"):
            label = SIDE_NAMES[side]
            try:
                status = self._hand_status_cb(side)
            except Exception:
                status = None
            prev = self._prev_hands[side]

            if status is None:
                if side in self._hand_ever:
                    if prev is not None:
                        self._q.put((f"{_now_text()} 【{label}·警告】反馈数据中断"
                                     f"（手已断开或订阅停止）。", "warn"))
                        self._hand_disconnected[side] = True
                else:
                    self._q.put((f"{_now_text()} 【{label}·信息】未连接"
                                 f"（无反馈数据）。", "info"))
                    self._hand_ever.add(side)
                self._prev_hands[side] = None
                continue
            self._hand_ever.add(side)
            if self._hand_disconnected[side]:
                self._hand_disconnected[side] = False
                self._q.put((f"{_now_text()} 【{label}·恢复】已重新连接。", "recover"))

            now = time.monotonic()
            stale = now - float(status.get("ts", now)) > self._stale_timeout
            if stale and not self._hand_stale_reported[side]:
                self._hand_stale_reported[side] = True
                self._q.put((f"{_now_text()} 【{label}·警告】反馈数据停更 "
                             f"{now - float(status.get('ts', now)):.0f} 秒。", "warn"))
            elif not stale and self._hand_stale_reported[side]:
                self._hand_stale_reported[side] = False
                self._q.put((f"{_now_text()} 【{label}·恢复】反馈数据已恢复更新。", "recover"))

            if prev is None:
                self._hand_initial_messages(side, label, status)
            else:
                self._hand_transition_messages(side, label, status, prev)
            self._prev_hands[side] = status
            if int(status.get("error", 0)) != 0 or int(status.get("state", 0)) == 3:
                self._hand_active_faults += 1

    def _hand_initial_messages(self, side: str, label: str, status: dict) -> None:
        err = int(status.get("error", 0))
        state = int(status.get("state", 0))
        temp = int(status.get("temperature", 0))
        if err != 0:
            line = (f"{_now_text()} 【{label}·故障】手级 状态:{ghand_state_text(state)}, "
                    f"错误:{ghand_error_text(err)}")
            if temp > 0:
                line += f", 温度:{temp}°C"
            self._q.put((line, "fault"))
        elif state != 1:
            line = f"{_now_text()} 【{label}·警告】手级 状态:{ghand_state_text(state)}"
            if temp > 0:
                line += f", 温度:{temp}°C"
            self._q.put((line, "warn"))
        self._hand_temp_messages(side, label, temp, None)
        # 关节级：错误码不论手整体状态都报（指认是哪根手指堵转/过流/缺相）；
        # 状态翻转只在手整体运行中时报，避免保护停止时 13 关节刷屏
        for base, (jstate, jerr) in sorted(status.get("joints", {}).items()):
            if jerr != 0:
                self._q.put((f"{_now_text()} 【{label}·故障】关节 {base}: "
                             f"{ghand_error_text(jerr)}", "fault"))
            elif state == 1 and jstate != 1:
                self._q.put((f"{_now_text()} 【{label}·警告】关节 {base}: 状态"
                             f"{ghand_state_text(jstate)}", "warn"))

    def _hand_transition_messages(self, side: str, label: str, status: dict,
                                  prev: dict) -> None:
        err = int(status.get("error", 0))
        state = int(status.get("state", 0))
        p_err = int(prev.get("error", 0))
        p_state = int(prev.get("state", 0))
        temp = int(status.get("temperature", 0))

        if (err, state) != (p_err, p_state):
            if err != 0:
                line = (f"{_now_text()} 【{label}·故障】手级 状态:{ghand_state_text(state)}, "
                        f"错误:{ghand_error_text(err)}")
                if temp > 0:
                    line += f", 温度:{temp}°C"
                self._q.put((line, "fault"))
            elif p_err != 0:
                self._q.put((f"{_now_text()} 【{label}·恢复】错误已清除，"
                             f"状态:{ghand_state_text(state)}", "recover"))
            elif state != 1:
                self._q.put((f"{_now_text()} 【{label}·警告】状态变为 "
                             f"{ghand_state_text(state)}", "warn"))
            else:
                self._q.put((f"{_now_text()} 【{label}·恢复】状态恢复正常"
                             f"（运行中）", "recover"))

        p_temp = int(prev.get("temperature", 0))
        self._hand_temp_messages(side, label, temp, p_temp)

        # 关节级：错误码不论手整体状态都报（指认是哪根手指堵转/过流/缺相）；
        # 状态翻转只在手整体运行中时报，避免保护停止时 13 关节刷屏
        joints = status.get("joints", {})
        p_joints = prev.get("joints", {})
        keys = set(joints) | set(p_joints)
        for base in sorted(keys):
            jstate, jerr = joints.get(base, (1, 0))
            p_jstate, p_jerr = p_joints.get(base, (1, 0))
            if (jstate, jerr) == (p_jstate, p_jerr):
                continue
            if jerr != 0:
                self._q.put((f"{_now_text()} 【{label}·故障】关节 {base}: "
                             f"{ghand_error_text(jerr)}", "fault"))
            elif p_jerr != 0:
                self._q.put((f"{_now_text()} 【{label}·恢复】关节 {base}: "
                             f"错误已清除", "recover"))
            elif state == 1 and jstate != 1:
                self._q.put((f"{_now_text()} 【{label}·警告】关节 {base}: 状态"
                             f"{ghand_state_text(jstate)}", "warn"))
            elif state == 1:
                self._q.put((f"{_now_text()} 【{label}·恢复】关节 {base}: "
                             f"状态恢复正常", "recover"))

    def _hand_temp_messages(self, side: str, label: str, temp: int,
                            p_temp: int | None) -> None:
        tbin = _temp_bin(temp, HAND_TEMP_WARN, HAND_TEMP_FAULT)
        p_tbin = None if p_temp is None else _temp_bin(p_temp, HAND_TEMP_WARN, HAND_TEMP_FAULT)
        if p_tbin is None or tbin != p_tbin:
            if tbin >= 2:
                tag = "fault" if tbin == 3 else "warn"
                thr = HAND_TEMP_FAULT if tbin == 3 else HAND_TEMP_WARN
                self._q.put((f"{_now_text()} 【{label}·{'故障' if tbin == 3 else '警告'}】"
                             f"手温度 {temp}°C ≥ {thr}°C "
                             f"{'故障' if tbin == 3 else '告警'}阈值", tag))
            elif p_tbin is not None and p_tbin >= 2:
                self._q.put((f"{_now_text()} 【{label}·恢复】手温度已回落"
                             f"（{temp}°C）", "recover"))

    # ---- 心跳 ----
    def _heartbeat(self) -> None:
        parts = []
        if self._mm is not None and self._last_seq is not None:
            mm_name = MODE_MACHINE_NAMES.get(self._prev_mode_machine, self._prev_mode_machine)
            parts.append(f"R1 seq={self._last_seq} 模式机={mm_name}")
        else:
            parts.append("R1: 无诊断数据（桥未运行/旧版）")
        for side in ("left", "right"):
            label = SIDE_NAMES[side]
            st = self._prev_hands[side]
            if st is None:
                parts.append(f"{label}=未连接")
            else:
                text = f"{label}={ghand_state_text(st.get('state', 0))}"
                err = int(st.get("error", 0))
                if err != 0:
                    text += f"/{ghand_error_text(err)}"
                parts.append(f"{text} {st.get('temperature', 0)}°C")
        if self._active_faults:
            line = (f"{_now_text()} 【心跳】存在 {self._active_faults} 项活动故障"
                    f"（详见上方）— " + ", ".join(parts))
            tag = "heartbeat"
        else:
            line = f"{_now_text()} 【心跳】一切正常 — " + ", ".join(parts)
            tag = "heartbeat"
        self._q.put((line, tag))


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="R1 + GHand5 错误分析（独立 CLI，机器人-only）")
    ap.add_argument("--once", action="store_true", help="单次快照后退出（有活动故障时退出码 1）")
    ap.add_argument("--diag", default=None, help="覆盖诊断 shm 名（默认读 config/hardware.yaml）")
    ap.add_argument("--poll", type=float, default=1.0, help="轮询周期 (s)")
    ap.add_argument("--heartbeat", type=float, default=30.0, help="心跳周期 (s)")
    args = ap.parse_args(argv)

    analyzer = ErrorAnalyzer(poll_interval=args.poll, heartbeat_interval=args.heartbeat,
                             diag_name=args.diag)

    if args.once:
        msgs, faults = analyzer.once()
        for line, _tag in msgs:
            print(line)
        if not msgs:
            print("（无输出：诊断 shm 不存在或本拍无活动故障）")
        return 1 if faults else 0

    analyzer.start()
    print("[analyzer] 持续监视中（Ctrl+C 退出）...")
    try:
        while True:
            msgs = analyzer.drain(100)
            for line, _tag in msgs:
                print(line)
            if not msgs:
                time.sleep(0.2)
    except KeyboardInterrupt:
        print()
    finally:
        analyzer.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
