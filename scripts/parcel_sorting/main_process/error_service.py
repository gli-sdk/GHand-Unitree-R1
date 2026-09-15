"""R1 + GHand5 error analysis (main-process side) — English rewrite of
GHand-R1-real/error_analyzer.py with two fixes:

  1) Per-joint hand errors now report in EVERY hand state.  The original gated
     all joint-level messages behind `if state == 1` (RUNNING) — exactly when a
     protective stop or abnormal run happens, the very per-joint errors the
     user needs were suppressed.  Here they always report, grouped by joint
     name (one line per transition category, e.g. "index_pip, middle_mcp:
     MOTOR_STALL"), so a protective stop is one informative line, not spam.
  2) All names are English: R1 slot names are real joint names (e.g.
     left_shoulder_pitch), hand sides are "Left hand"/"Right hand", hand joint
     names carry a short description (e.g. "index_pip (index PIP)"), and
     ErrorCode names come from the SDK enum itself (e.g. MOTOR_STALL).

Data sources (unchanged from the original):
  * R1: the C++ bridge's diagnostic shm /r1ghand_bridge_diag (568B =
    8B header '<IB3x' + 35 slots x 16B '<IB3x2hf').  Slot index == DDS
    motor_state() index; motorstate bit definitions are unpublished, so the
    raw hex is shown.
  * Hands: the EtherCAT master is owned by this process — hand status is
    injected as hand_status_cb(side) -> dict | None (HandService.get_status).

Channels:
  error.start / error.stop
  error.emit {line, tag}   (renderer-side op messages, e.g. clear-fault results)
  error.get_state -> {running, active_faults}
Events: error.message {line, tag}   tag: fault/warn/recover/info/op/heartbeat
"""

from __future__ import annotations

import mmap
import os
import queue
import struct
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config  # noqa: E402

from .ipc import IpcBus  # noqa: E402

_CFG = load_config()
DEFAULT_DIAG_NAME = _CFG.hardware.shm.diag_name
DEFAULT_DIAG_SIZE = _CFG.hardware.shm.diag_size

# ---- diag shm layout (must mirror r1_arm_json_bridge.cpp DiagShm/DiagSlot) ----
DIAG_HEADER_FMT = "<IB3x"          # seq u32 + mode_machine u8 + pad3 = 8B
DIAG_SLOT_FMT = "<IB3x2hf"         # motorstate u32 + mode u8 + pad3 + temp i16x2 + vol f32 = 16B
DIAG_HEADER_SIZE = 8
DIAG_SLOT_SIZE = 16
NUM_IDL_SLOTS = 35
EXPECTED_DIAG_SIZE = 568           # 8 + 35*16

# The 13 joints the bridge actually commands (DDS_IDX); the mode==0
# not-enabled warning only applies to these slots — legs (0-11)/waist_roll
# (12) are not driven by this bridge and their feedback mode is always 0.
COMMANDED_SLOTS = frozenset({15, 16, 17, 18, 19, 22, 23, 24, 25, 26, 29, 30, 13})
# The 27 real motor slots; 14/20/21/27/28/31-34 are unused.
REAL_SLOTS = frozenset(set(range(0, 12)) | {12, 13} | set(range(15, 20))
                       | set(range(22, 27)) | {29, 30})

# Slot index -> real joint name (English, per r1_ankle_swing_example.cpp)
SLOT_NAMES = {
    0: "left_hip_pitch", 1: "left_hip_roll", 2: "left_hip_yaw", 3: "left_knee",
    4: "left_ankle_pitch", 5: "left_ankle_roll",
    6: "right_hip_pitch", 7: "right_hip_roll", 8: "right_hip_yaw", 9: "right_knee",
    10: "right_ankle_pitch", 11: "right_ankle_roll",
    12: "waist_roll", 13: "waist_yaw",
    15: "left_shoulder_pitch", 16: "left_shoulder_roll", 17: "left_shoulder_yaw",
    18: "left_elbow", 19: "left_wrist_roll",
    22: "right_shoulder_pitch", 23: "right_shoulder_roll", 24: "right_shoulder_yaw",
    25: "right_elbow", 26: "right_wrist_roll",
    29: "head_pitch", 30: "head_yaw",
}

R1_TEMP_WARN, R1_TEMP_FAULT = 75, 90      # °C, empirical defaults
HAND_TEMP_WARN, HAND_TEMP_FAULT = 50, 60
STALE_TIMEOUT = 5.0

MODE_MACHINE_NAMES = {0: "PR (series)", 1: "AB (parallel)"}

# Hand joint base names -> short English description
GHAND_JOINT_NAMES = {
    "thumb_mcp": "thumb MCP", "thumb_tmc_fe": "thumb TMC flex/extend",
    "thumb_tmc_aa": "thumb TMC abduct", "thumb_tmc_ps": "thumb TMC oppose",
    "index_pip": "index PIP", "index_mcp": "index MCP",
    "ff_mcp_aa": "index MCP abduct",
    "middle_pip": "middle PIP", "middle_mcp": "middle MCP",
    "ring_pip": "ring PIP", "ring_mcp": "ring MCP",
    "little_pip": "little PIP", "little_mcp": "little MCP",
}
SIDE_NAMES = {"left": "Left hand", "right": "Right hand"}

BRIDGE_REBUILD_HINT = (
    "rebuild and restart the bridge: "
    "bash ~/R1Ghand/scripts/GHand-R1-real/build_r1_bridges.sh "
    "/home/gl/unitree_sdk2-main, then pkill -f r1_arm_json_bridge and restart it"
)


def _error_names() -> dict[int, str]:
    """ErrorCode value -> English name, straight from the SDK enum when
    importable (guarantees the description always matches the firmware)."""
    try:
        from ghand.types import ErrorCode
        return {int(e.value): str(e.name).lower() for e in ErrorCode}
    except Exception:
        return {0: "normal",
                1: "motor hardware overcurrent", 2: "motor software overcurrent",
                3: "motor bus overcurrent", 4: "motor phase loss",
                5: "motor stall", 6: "motor driver overtemperature",
                7: "motor communication error",
                11: "joint conflict", 12: "fingertip conflict",
                21: "low temperature", 22: "high temperature",
                23: "low voltage", 24: "high voltage",
                31: "tactile sensor error",
                101: "parameter error", 102: "timeout",
                201: "unknown error"}


def _state_names() -> dict[int, str]:
    try:
        from ghand.types import State
        return {int(s.value): str(s.name).lower() for s in State}
    except Exception:
        return {0: "stopped", 1: "running", 2: "abnormal running",
                3: "protective stopped"}


GHAND_ERROR_NAMES = _error_names()
GHAND_STATE_NAMES = _state_names()


def _temp_bin(t: int, warn: int, fault: int) -> int:
    if t <= 0:
        return 0
    if t >= fault:
        return 3
    if t >= warn:
        return 2
    return 1


def _now_text() -> str:
    return time.strftime("%H:%M:%S")


def _joint_label(base: str) -> str:
    desc = GHAND_JOINT_NAMES.get(base)
    return f"{base} ({desc})" if desc else base


@dataclass(frozen=True)
class SlotInfo:
    motorstate: int
    mode: int
    t0: int
    t1: int
    vol: float


class ErrorAnalyzer:
    """Polls the R1 diag shm + injected hand status on a background thread;
    transition-dedup'd messages in English, drained via a queue."""

    def __init__(self, *, poll_interval: float = 1.0, heartbeat_interval: float = 30.0,
                 diag_name: str | None = None, diag_size: int | None = None,
                 hand_status_cb=None, stale_timeout: float = STALE_TIMEOUT):
        self._poll_interval = poll_interval
        self._heartbeat_interval = heartbeat_interval
        self._diag_name = diag_name or DEFAULT_DIAG_NAME
        self._diag_size = diag_size or DEFAULT_DIAG_SIZE
        self._hand_status_cb = hand_status_cb
        self._stale_timeout = stale_timeout
        self._q: "queue.Queue[tuple[str, str]]" = queue.Queue()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._mm: mmap.mmap | None = None

        self._prev_slots: dict[int, tuple[int, int, int]] = {}
        self._prev_mode_machine: int | None = None
        self._last_seq: int | None = None
        self._last_seq_ts: float = 0.0
        self._stale_reported = False
        self._open_fail_reported = False

        self._prev_hands: dict[str, dict | None] = {"left": None, "right": None}
        self._hand_ever: set[str] = set()
        self._hand_stale_reported: dict[str, bool] = {"left": False, "right": False}
        self._hand_disconnected: dict[str, bool] = {"left": False, "right": False}

        self._active_faults = 0
        self._last_heartbeat = 0.0

    # ---- lifecycle ----
    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._try_open_diag()
        self._thread = threading.Thread(target=self._run, name="error-analyzer",
                                        daemon=True)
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
        self._q.put((line, tag))

    def drain(self, max_items: int = 200) -> list[tuple[str, str]]:
        items: list[tuple[str, str]] = []
        for _ in range(max_items):
            try:
                items.append(self._q.get_nowait())
            except queue.Empty:
                break
        return items

    @property
    def active_faults(self) -> int:
        return self._active_faults

    # ---- shm ----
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
                self._open_fail_reported = False   # keep hinting until fixed
                return
            self._mm = mmap.mmap(fd, self._diag_size, mmap.MAP_SHARED, mmap.PROT_READ)
        finally:
            try:
                os.close(fd)
            except OSError:
                pass

    def _read_robot(self) -> dict | None:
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

    # ---- main loop ----
    def _run(self) -> None:
        while not self._stop.wait(self._poll_interval):
            try:
                self._poll_once()
            except Exception as exc:
                self._q.put((f"{_now_text()} [INTERNAL] analyzer error: {exc}",
                             "warn"))

    def _poll_once(self) -> None:
        self._analyze_robot()
        self._analyze_hands()
        now = time.monotonic()
        if now - self._last_heartbeat >= self._heartbeat_interval:
            self._last_heartbeat = now
            self._heartbeat()

    # ---- R1 analysis ----
    def _analyze_robot(self) -> None:
        if self._mm is None:
            self._try_open_diag()
            if self._mm is None and not self._open_fail_reported:
                self._open_fail_reported = True
                self._q.put((f"{_now_text()} [R1·info] diag shm "
                             f"/dev/shm{self._diag_name} not found — bridge is "
                             f"old or not running. {BRIDGE_REBUILD_HINT}", "info"))
            return
        if self._open_fail_reported:
            self._open_fail_reported = False
            self._q.put((f"{_now_text()} [R1·recover] diag shm found, "
                         f"analysis started.", "recover"))

        snap = self._read_robot()
        if snap is None:
            return
        now = time.monotonic()
        seq = snap["seq"]
        if self._last_seq is None:
            self._last_seq = seq
            self._last_seq_ts = now
        elif seq != self._last_seq:
            if self._stale_reported:
                self._stale_reported = False
                self._q.put((f"{_now_text()} [R1·recover] diag data updating "
                             f"again.", "recover"))
            self._last_seq = seq
            self._last_seq_ts = now
        elif now - self._last_seq_ts > self._stale_timeout and not self._stale_reported:
            self._stale_reported = True
            self._q.put((f"{_now_text()} [R1·warn] diag data stale for "
                         f"{now - self._last_seq_ts:.0f}s (bridge exited?).",
                         "warn"))

        mm = snap["mode_machine"]
        if self._prev_mode_machine is not None and mm != self._prev_mode_machine:
            self._q.put((f"{_now_text()} [R1·info] mode machine: "
                         f"{MODE_MACHINE_NAMES.get(self._prev_mode_machine, self._prev_mode_machine)}"
                         f" -> {MODE_MACHINE_NAMES.get(mm, mm)}", "info"))
        self._prev_mode_machine = mm

        faults = 0
        for i in sorted(REAL_SLOTS):
            si = snap["slots"][i]
            name = SLOT_NAMES.get(i, f"slot{i}")
            tmax = max(si.t0, si.t1)
            tbin = _temp_bin(tmax, R1_TEMP_WARN, R1_TEMP_FAULT)
            key = (si.motorstate, si.mode, tbin)
            if i not in self._prev_slots:
                if si.motorstate:
                    self._q.put((f"{_now_text()} [R1·fault] {name} (DDS slot {i}): "
                                 f"motorstate=0x{si.motorstate:08X} (bit meanings "
                                 f"unpublished — check vendor firmware docs)", "fault"))
                elif i in COMMANDED_SLOTS and si.mode == 0:
                    self._q.put((f"{_now_text()} [R1·warn] {name} (DDS slot {i}): "
                                 f"mode=0 — joint not enabled", "warn"))
                if tbin == 3:
                    self._q.put((f"{_now_text()} [R1·fault] {name} (DDS slot {i}): "
                                 f"temperature {tmax}°C >= {R1_TEMP_FAULT}°C "
                                 f"fault threshold", "fault"))
                elif tbin == 2:
                    self._q.put((f"{_now_text()} [R1·warn] {name} (DDS slot {i}): "
                                 f"temperature {tmax}°C >= {R1_TEMP_WARN}°C "
                                 f"warn threshold", "warn"))
            else:
                p_ms, p_mode, p_tbin = self._prev_slots[i]
                if si.motorstate != p_ms:
                    if si.motorstate:
                        self._q.put((f"{_now_text()} [R1·fault] {name} (DDS slot {i}): "
                                     f"motorstate=0x{si.motorstate:08X} (bit meanings "
                                     f"unpublished — check vendor firmware docs)",
                                     "fault"))
                    else:
                        self._q.put((f"{_now_text()} [R1·recover] {name} "
                                     f"(DDS slot {i}): motorstate cleared", "recover"))
                if i in COMMANDED_SLOTS and si.mode != p_mode:
                    if si.mode == 0:
                        self._q.put((f"{_now_text()} [R1·warn] {name} (DDS slot {i}): "
                                     f"mode=0 — joint not enabled", "warn"))
                    else:
                        self._q.put((f"{_now_text()} [R1·recover] {name} "
                                     f"(DDS slot {i}): mode=1 re-enabled", "recover"))
                if tbin != p_tbin:
                    if tbin >= 2:
                        tag = "fault" if tbin == 3 else "warn"
                        thr = R1_TEMP_FAULT if tbin == 3 else R1_TEMP_WARN
                        self._q.put((f"{_now_text()} [R1·{'fault' if tbin == 3 else 'warn'}] "
                                     f"{name} (DDS slot {i}): temperature {tmax}°C >= "
                                     f"{thr}°C", tag))
                    elif p_tbin >= 2:
                        self._q.put((f"{_now_text()} [R1·recover] {name} "
                                     f"(DDS slot {i}): temperature back to {tmax}°C",
                                     "recover"))
            if si.motorstate:
                faults += 1
            if tbin == 3:
                faults += 1
            self._prev_slots[i] = key
        self._active_faults = faults

    # ---- hand analysis ----
    def _analyze_hands(self) -> None:
        if self._hand_status_cb is None:
            return
        for side in ("left", "right"):
            label = SIDE_NAMES[side]
            try:
                status = self._hand_status_cb(side)
            except Exception:
                status = None
            prev = self._prev_hands[side]

            if status is None:
                if side in self._hand_ever and prev is not None:
                    self._q.put((f"{_now_text()} [{label}·warn] feedback lost "
                                 f"(hand disconnected or subscription stopped).",
                                 "warn"))
                    self._hand_disconnected[side] = True
                elif side not in self._hand_ever:
                    self._q.put((f"{_now_text()} [{label}·info] not connected "
                                 f"(no feedback data).", "info"))
                    self._hand_ever.add(side)
                self._prev_hands[side] = None
                continue
            self._hand_ever.add(side)
            if self._hand_disconnected[side]:
                self._hand_disconnected[side] = False
                self._q.put((f"{_now_text()} [{label}·recover] reconnected.",
                             "recover"))

            now = time.monotonic()
            stale = now - float(status.get("ts", now)) > self._stale_timeout
            if stale and not self._hand_stale_reported[side]:
                self._hand_stale_reported[side] = True
                self._q.put((f"{_now_text()} [{label}·warn] feedback stale for "
                             f"{now - float(status.get('ts', now)):.0f}s.", "warn"))
            elif not stale and self._hand_stale_reported[side]:
                self._hand_stale_reported[side] = False
                self._q.put((f"{_now_text()} [{label}·recover] feedback updating "
                             f"again.", "recover"))

            if prev is None:
                self._hand_initial_messages(side, label, status)
            else:
                self._hand_transition_messages(side, label, status, prev)
            self._prev_hands[side] = status

    def _hand_initial_messages(self, side: str, label: str, status: dict) -> None:
        err = int(status.get("error", 0))
        state = int(status.get("state", 0))
        temp = int(status.get("temperature", 0))
        if err != 0:
            self._q.put((f"{_now_text()} [{label}·fault] hand error {err} "
                         f"({GHAND_ERROR_NAMES.get(err, 'unknown')}), state: "
                         f"{GHAND_STATE_NAMES.get(state, state)}", "fault"))
        elif state != 1:
            self._q.put((f"{_now_text()} [{label}·warn] state: "
                         f"{GHAND_STATE_NAMES.get(state, state)}", "warn"))
        self._hand_temp_messages(side, label, temp, None)
        # FIX (original gated this behind state == 1): always report per-joint
        self._joint_group_messages(label, status.get("joints", {}), None)

    def _hand_transition_messages(self, side: str, label: str, status: dict,
                                  prev: dict) -> None:
        err = int(status.get("error", 0))
        state = int(status.get("state", 0))
        p_err = int(prev.get("error", 0))
        p_state = int(prev.get("state", 0))

        if (err, state) != (p_err, p_state):
            if err != 0:
                self._q.put((f"{_now_text()} [{label}·fault] hand error {err} "
                             f"({GHAND_ERROR_NAMES.get(err, 'unknown')}), state: "
                             f"{GHAND_STATE_NAMES.get(state, state)}", "fault"))
            elif p_err != 0:
                self._q.put((f"{_now_text()} [{label}·recover] error cleared, "
                             f"state: {GHAND_STATE_NAMES.get(state, state)}",
                             "recover"))
            elif state != 1:
                self._q.put((f"{_now_text()} [{label}·warn] state changed to "
                             f"{GHAND_STATE_NAMES.get(state, state)}", "warn"))
            else:
                self._q.put((f"{_now_text()} [{label}·recover] state back to "
                             f"normal (running)", "recover"))

        temp = int(status.get("temperature", 0))
        p_temp = int(prev.get("temperature", 0))
        self._hand_temp_messages(side, label, temp, p_temp)

        # FIX (original gated this behind state == 1): per-joint errors must
        # report in EVERY state — protective stop / abnormal run is exactly
        # when they matter most.  Transition-dedup keeps this to one line per
        # category change (joint names grouped).
        self._joint_group_messages(label, status.get("joints", {}),
                                   prev.get("joints", {}))

    def _joint_group_messages(self, label: str, joints: dict,
                              p_joints: dict | None) -> None:
        """One message per transition category, listing the joint names."""
        groups: dict[str, list[str]] = {}
        keys = set(joints)
        if p_joints is not None:
            keys |= set(p_joints)
        for base in sorted(keys):
            jname = _joint_label(base)
            jstate, jerr = joints.get(base, (1, 0))
            if p_joints is None:
                if jerr != 0:
                    groups.setdefault("fault", []).append(jname)
                elif jstate != 1:
                    groups.setdefault("warn", []).append(jname)
                continue
            p_jstate, p_jerr = p_joints.get(base, (1, 0))
            if (jstate, jerr) == (p_jstate, p_jerr):
                continue
            if jerr != 0:
                groups.setdefault("fault", []).append(
                    f"{jname} (err {jerr} "
                    f"{GHAND_ERROR_NAMES.get(jerr, 'unknown')})")
            elif p_jerr != 0:
                groups.setdefault("recover", []).append(jname)
            elif jstate != 1:
                groups.setdefault("warn", []).append(
                    f"{jname} ({GHAND_STATE_NAMES.get(jstate, jstate)})")
            else:
                groups.setdefault("recover", []).append(jname)

        if "fault" in groups:
            self._q.put((f"{_now_text()} [{label}·fault] joints: "
                         f"{', '.join(groups['fault'])}", "fault"))
        if "warn" in groups:
            self._q.put((f"{_now_text()} [{label}·warn] joints: "
                         f"{', '.join(groups['warn'])}", "warn"))
        if "recover" in groups:
            self._q.put((f"{_now_text()} [{label}·recover] joints: "
                         f"{', '.join(groups['recover'])}", "recover"))

    def _hand_temp_messages(self, side: str, label: str, temp: int,
                            p_temp: int | None) -> None:
        tbin = _temp_bin(temp, HAND_TEMP_WARN, HAND_TEMP_FAULT)
        p_tbin = None if p_temp is None else _temp_bin(p_temp, HAND_TEMP_WARN,
                                                       HAND_TEMP_FAULT)
        if p_tbin is None or tbin != p_tbin:
            if tbin >= 2:
                tag = "fault" if tbin == 3 else "warn"
                thr = HAND_TEMP_FAULT if tbin == 3 else HAND_TEMP_WARN
                self._q.put((f"{_now_text()} [{label}·{'fault' if tbin == 3 else 'warn'}] "
                             f"hand temperature {temp}°C >= {thr}°C", tag))
            elif p_tbin is not None and p_tbin >= 2:
                self._q.put((f"{_now_text()} [{label}·recover] hand temperature "
                             f"back to {temp}°C", "recover"))

    # ---- heartbeat ----
    def _heartbeat(self) -> None:
        parts = []
        if self._mm is not None and self._last_seq is not None:
            mm_name = MODE_MACHINE_NAMES.get(self._prev_mode_machine,
                                             self._prev_mode_machine)
            parts.append(f"R1 seq={self._last_seq} mode={mm_name}")
        else:
            parts.append("R1: no diag data (bridge not running / old version)")
        for side in ("left", "right"):
            st = self._prev_hands[side]
            if st is None:
                parts.append(f"{SIDE_NAMES[side]}=not connected")
            else:
                parts.append(
                    f"{SIDE_NAMES[side]}="
                    f"{GHAND_STATE_NAMES.get(st.get('state', 0), '?')} "
                    f"{st.get('temperature', 0)}°C")
        if self._active_faults:
            line = (f"{_now_text()} [heartbeat] {self._active_faults} active "
                    f"fault(s) — " + ", ".join(parts))
        else:
            line = f"{_now_text()} [heartbeat] all clear — " + ", ".join(parts)
        self._q.put((line, "heartbeat"))


class ErrorService:
    """Bus-facing wrapper: forwards analyzer messages as error.message events."""

    def __init__(self, bus: IpcBus, hand_status_cb=None) -> None:
        self._bus = bus
        self._analyzer = ErrorAnalyzer(hand_status_cb=hand_status_cb)
        self._running = False
        self._stop_pump = threading.Event()
        self._pump = threading.Thread(target=self._pump_loop, name="error-pump",
                                      daemon=True)
        self._pump.start()
        self._register_ipc()

    def _register_ipc(self) -> None:
        b = self._bus
        b.register("error.start", self._on_start)
        b.register("error.stop", self._on_stop)
        b.register("error.emit", self._on_emit)
        b.register("error.get_state", self._on_get_state)

    def _pump_loop(self) -> None:
        while not self._stop_pump.wait(0.1):
            for line, tag in self._analyzer.drain(200):
                self._bus.emit("error.message", {"line": line, "tag": tag})

    def _on_start(self, _p: dict) -> dict:
        self._analyzer.start()
        self._running = True
        return {"ok": True}

    def _on_stop(self, _p: dict) -> dict:
        self._analyzer.stop()
        self._running = False
        return {"ok": True}

    def _on_emit(self, p: dict) -> dict:
        self._analyzer.emit(str(p.get("line", "")), str(p.get("tag", "op")))
        return {"ok": True}

    def _on_get_state(self, _p: dict) -> dict:
        return {"ok": True, "running": self._running,
                "active_faults": self._analyzer.active_faults}

    def shutdown(self) -> None:
        self._stop_pump.set()
        self._analyzer.stop()
