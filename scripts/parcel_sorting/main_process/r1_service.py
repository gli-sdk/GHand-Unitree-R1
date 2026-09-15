"""R1 upper-body service (main-process side) — talks to the C++ bridge via
POSIX shared memory, ported from control_r1ghand_gui_direct.py.

SHM protocol (mirrors r1_arm_json_bridge.cpp):
    cmd   /r1ghand_bridge_shm    64B: 'ii' + 13f  (mode=1 active/0 off, counter, targets[rad])
    state /r1ghand_bridge_state  176B: 13f|13f|13f|pad4|t_ns u64|seq u64
                                 (joints in joint_idx order, freshness heartbeat =
                                  seq@168 — bridge bumps it at 2 kHz; @52 is dq[0],
                                  not a heartbeat, in this layout)

Safety ("不能猛冲" / no jerky motion):
  * Slider changes only update *targets*; a 100 Hz ramp thread velocity-limits
    the motion (arm 0.6 rad/s, head/waist 0.35 rad/s) and flushes only on change.
  * Enabling requires triple validation: state shm readable + not all-zero +
    heartbeat fresh.  On success targets snap to the real robot pose so the
    robot never jumps toward stale zeros; on failure all sends stay blocked.

Channels:
  r1.set_target {name, rad} / r1.set_targets {targets}
  r1.enable -> {ok, message, positions?}   r1.disable
  r1.snapshot -> {enabled, positions, targets}   r1.get_limits -> {limits}
Events: r1.status {enabled, message}
"""

from __future__ import annotations

import mmap
import os
import struct
import sys
import threading
import time
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config  # noqa: E402

from .ipc import IpcBus  # noqa: E402

CFG = load_config()

CMD_NAME = CFG.hardware.shm.cmd_name
CMD_SIZE = CFG.hardware.shm.cmd_size            # 64
STATE_NAME = CFG.hardware.shm.state_name
STATE_SIZE = CFG.hardware.shm.state_size        # 176 (q|dq|tau|pad4|t_ns|seq)
STATE_SEQ_OFF = 13 * 3 * 4 + 4 + 8              # seq(u64) 心跳槽 @168

# 13 joints in bridge order (index = slot in cmd/state shm)
JOINT_ORDER: list[str] = sorted(
    CFG.hardware.shm.joint_idx.items(), key=lambda kv: kv[1]
)
JOINT_ORDER = [name for name, _ in JOINT_ORDER]

ARM_VMAX = 0.6      # rad/s — arm joints (gentle but responsive)
NECK_VMAX = 0.35    # rad/s — head pitch/yaw + waist yaw (even softer)
RAMP_DT = 0.01      # 100 Hz
HARD_CLAMP = 3.8    # absolute write clamp, same as the original GUI

_DEFAULT_LIMIT = (-3.14, 3.14)


def _is_arm_joint(name: str) -> bool:
    return ("shoulder" in name) or ("elbow" in name) or ("wrist" in name)


def load_urdf_limits(urdf_path: Path) -> dict[str, tuple[float, float]]:
    """joint name -> (lower, upper) from the URDF; default ±pi when absent."""
    import xml.etree.ElementTree as ET

    limits: dict[str, tuple[float, float]] = {}
    try:
        root = ET.parse(urdf_path).getroot()
        for joint in root.iter("joint"):
            name = joint.get("name")
            limit = joint.find("limit")
            if name is None or limit is None:
                continue
            try:
                lo = float(limit.get("lower"))
                hi = float(limit.get("upper"))
            except (TypeError, ValueError):
                continue
            if hi > lo:
                limits[name] = (lo, hi)
    except Exception:
        pass
    return limits


class R1Service:
    def __init__(self, bus: IpcBus, urdf_path: Path | None = None) -> None:
        self._bus = bus
        self._limits = load_urdf_limits(urdf_path or CFG.paths.package.urdf)

        self._cmd_mm: mmap.mmap | None = None
        self._state_mm: mmap.mmap | None = None
        self._counter = 0

        self._lock = threading.Lock()
        self._enabled = False
        self._targets: dict[str, float] = {n: 0.0 for n in JOINT_ORDER}
        self._current: dict[str, float] = {n: 0.0 for n in JOINT_ORDER}
        self._flushed: dict[str, float] | None = None

        self._stop = threading.Event()
        self._ramp_thread = threading.Thread(target=self._ramp_loop,
                                             name="r1-ramp", daemon=True)
        self._wd_thread = threading.Thread(target=self._watchdog_loop,
                                           name="r1-watchdog", daemon=True)
        self._init_shm()
        self._ramp_thread.start()
        self._wd_thread.start()
        self._register_ipc()

    # ---- IPC ----
    def _register_ipc(self) -> None:
        b = self._bus
        b.register("r1.set_target", self._on_set_target)
        b.register("r1.set_targets", self._on_set_targets)
        b.register("r1.enable", self._on_enable)
        b.register("r1.disable", self._on_disable)
        b.register("r1.snapshot", self._on_snapshot)
        b.register("r1.get_limits", self._on_get_limits)

    def _on_set_target(self, p: dict) -> dict:
        name = p.get("name")
        try:
            rad = float(p.get("rad"))
        except (TypeError, ValueError):
            return {"ok": False, "message": "bad rad"}
        if name not in self._targets:
            return {"ok": False, "message": f"unknown joint {name}"}
        with self._lock:
            self._targets[name] = self._clamp(name, rad)
        return {"ok": True}

    def _on_set_targets(self, p: dict) -> dict:
        targets = p.get("targets") or {}
        with self._lock:
            for name, rad in targets.items():
                if name in self._targets:
                    try:
                        self._targets[name] = self._clamp(name, float(rad))
                    except (TypeError, ValueError):
                        pass
        return {"ok": True}

    def _on_enable(self, _p: dict) -> dict:
        ok, reason, positions = self.enable()
        if ok:
            self._bus.emit("r1.status", {"enabled": True, "message": "R1 sync enabled"})
        return {"ok": ok, "message": reason, "positions": positions}

    def _on_disable(self, _p: dict) -> dict:
        self.disable()
        return {"ok": True}

    def _on_snapshot(self, _p: dict) -> dict:
        with self._lock:
            return {"ok": True,
                    "enabled": self._enabled,
                    "positions": dict(self._current),
                    "targets": dict(self._targets)}

    def _on_get_limits(self, _p: dict) -> dict:
        return {"ok": True, "limits": {n: self._limits.get(n, _DEFAULT_LIMIT)
                                       for n in JOINT_ORDER}}

    # ---- helpers ----
    def _clamp(self, name: str, rad: float) -> float:
        lo, hi = self._limits.get(name, _DEFAULT_LIMIT)
        return max(lo, min(hi, rad))

    @property
    def enabled(self) -> bool:
        with self._lock:
            return self._enabled

    # ---- SHM ----
    def _init_shm(self) -> None:
        """Open cmd shm (create if missing) and state shm.
        ftruncate only when the size differs — mapping more than the file size
        (e.g. stale 56B state from the old bridge) would SIGBUS on access."""
        path = "/dev/shm" + CMD_NAME
        fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o666)
        try:
            if os.fstat(fd).st_size != CMD_SIZE:
                os.ftruncate(fd, CMD_SIZE)
            self._cmd_mm = mmap.mmap(fd, CMD_SIZE, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
        finally:
            os.close(fd)
        try:
            sfd = os.open("/dev/shm" + STATE_NAME, os.O_RDWR | os.O_CREAT, 0o666)
            try:
                if os.fstat(sfd).st_size != STATE_SIZE:
                    os.ftruncate(sfd, STATE_SIZE)
                self._state_mm = mmap.mmap(sfd, STATE_SIZE, mmap.MAP_SHARED, mmap.PROT_READ)
            finally:
                os.close(sfd)
        except OSError:
            self._state_mm = None   # bridge not running; reported on enable

    def _read_heartbeat(self) -> int:
        """seq(u64) @168 — 桥每拍自增的帧序号，两次读数不等 ⇒ 桥还在写。
        旧版 56B 布局里 @52 是第 14 个 float，176B 布局里是 dq[0]，不可混用。"""
        if self._state_mm is None:
            return -1
        try:
            return struct.unpack_from("<Q", self._state_mm[STATE_SEQ_OFF:STATE_SEQ_OFF + 8], 0)[0]
        except (ValueError, OSError):
            return -1

    def read_state(self) -> dict[str, float] | None:
        """Current bridge pose; None if unreadable or all-zero (no robot state)."""
        if self._state_mm is None:
            return None
        try:
            vals = struct.unpack_from("<" + "f" * 13, self._state_mm[0:52], 0)
        except (ValueError, OSError):
            return None
        if all(abs(v) < 1e-9 for v in vals):
            return None
        return dict(zip(JOINT_ORDER, vals))

    def fresh_state(self) -> tuple[dict | None, str]:
        """State only if freshly written — readable + not all-zero + heartbeat
        bumped within 0.12 s (the same triple check as enable()).  Returns
        (state, reason); state is None on failure, reason explains why."""
        if self._state_mm is None:
            return None, "cannot read state shm — is the bridge running?"
        state = self.read_state()
        if state is None:
            return None, "robot state is all zero — no valid joint feedback"
        hb0 = self._read_heartbeat()
        time.sleep(0.12)
        hb1 = self._read_heartbeat()
        if hb0 == hb1:
            return None, "state heartbeat stale — bridge is not writing"
        return state, ""

    def _flush(self, positions: dict[str, float], mode: int) -> None:
        if self._cmd_mm is None:
            return
        vals = [positions[n] for n in JOINT_ORDER]
        self._counter += 1
        data = struct.pack("<ii" + "f" * len(JOINT_ORDER),
                           mode, self._counter, *vals)
        try:
            self._cmd_mm[0:len(data)] = data
        except (ValueError, OSError):
            pass

    def _write_off(self) -> None:
        if self._cmd_mm is None:
            return
        self._counter += 1
        try:
            self._cmd_mm[0:8] = struct.pack("<ii", 0, self._counter)
        except (ValueError, OSError):
            pass

    # ---- enable / disable ----
    def enable(self) -> tuple[bool, str, dict | None]:
        """Triple validation before the bridge may command the robot."""
        with self._lock:
            if self._enabled:
                return True, "already enabled", dict(self._current)
        if self._state_mm is None:
            return False, "cannot read state shm — is the bridge running?", None
        state = self.read_state()
        if state is None:
            return False, "robot state is all zero — no valid joint feedback", None
        hb0 = self._read_heartbeat()
        time.sleep(0.12)
        hb1 = self._read_heartbeat()
        if hb0 == hb1:
            return False, "state heartbeat stale — bridge is not writing", None
        with self._lock:
            # snap to the real pose so enabling never causes a jump
            self._targets = dict(state)
            self._current = dict(state)
            self._flushed = None
            self._enabled = True
        self._flush(state, mode=1)
        return True, "synced to real robot pose", dict(state)

    def disable(self) -> None:
        with self._lock:
            if not self._enabled:
                return
            self._enabled = False
        self._write_off()
        self._bus.emit("r1.status", {"enabled": False, "message": "R1 sync disabled"})

    # ---- motion ----
    def _ramp_loop(self) -> None:
        """100 Hz velocity-limited interpolation toward targets."""
        while not self._stop.wait(RAMP_DT):
            with self._lock:
                if not self._enabled:
                    continue
                targets = dict(self._targets)
                current = dict(self._current)
            changed = False
            for name in JOINT_ORDER:
                vmax = ARM_VMAX if _is_arm_joint(name) else NECK_VMAX
                step = vmax * RAMP_DT
                d = targets[name] - current[name]
                if abs(d) > 1e-5:
                    changed = True
                    current[name] += max(-step, min(step, d))
            if not changed:
                continue
            with self._lock:
                self._current = current
                if self._flushed is None or any(
                        abs(current[n] - self._flushed[n]) > 5e-4
                        for n in JOINT_ORDER):
                    flushable = {n: max(-HARD_CLAMP, min(HARD_CLAMP, current[n]))
                                 for n in JOINT_ORDER}
                    self._flushed = dict(flushable)
                    self._flush(flushable, mode=1)

    def _watchdog_loop(self) -> None:
        """Disable sync if the bridge stops bumping the heartbeat."""
        while not self._stop.wait(0.5):
            if not self.enabled:
                continue
            hb0 = self._read_heartbeat()
            time.sleep(0.12)
            hb1 = self._read_heartbeat()
            if hb0 == hb1:
                with self._lock:
                    if not self._enabled:
                        continue
                    self._enabled = False
                self._write_off()
                self._bus.emit("r1.status",
                               {"enabled": False,
                                "message": "state heartbeat lost — R1 sync "
                                           "disabled (bridge stopped?)"})

    def shutdown(self) -> None:
        self.disable()
        self._stop.set()
        for t in (self._ramp_thread, self._wd_thread):
            if t.is_alive():
                t.join(timeout=1.0)
