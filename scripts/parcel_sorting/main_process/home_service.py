"""Home pose service (main-process side) — 设置原点 / 返回原点, ported from
the PICO tab of control_r1ghand_gui_direct.py (_set_home / _go_home /
_pico_return_tick / _load_home_file).

设置原点 (home.save): remember the current REAL pose — the 10 arm joints plus
    waist_yaw, read from the bridge state shm with a freshness check — into
    the same persistent file the original GUI uses
    (CONFIG.paths.runtime.home_q_file), same JSON format, so both programs
    share one home pose.
返回原点 (home.go): drive the arms (+ waist when the file stores one) back to
    the home pose with the original's 60-step / 33 ms smoothstep interpolation
    (~2 s).  Targets go through R1Service, so the 100 Hz velocity-limited ramp
    applies on top of the interpolation (不能猛冲).  If R1 sync is off it is
    enabled first (triple-validated) — strictly safer than the original, which
    flushed mode=1 even when the bridge state was unreadable.  If the home pose
    was never saved, the call fails instead of moving to a magic fixed pose;
    if the bridge heartbeat is lost mid-return, the return aborts.

Waist restore priority (same as the original): the persisted home waist when
the file has one; otherwise the waist is left untouched.

Channels:
  home.save -> {ok, message}
  home.go   -> {ok, message}
  home.get  -> {ok, exists, data, file}
Events: home.status   {ok, message, op}       (op = "save" | "go", completion)
        home.progress {percent, positions}    (~33 ms during return, so the
                                               arm sliders follow the motion)
"""

from __future__ import annotations

import json
import sys
import threading
import time
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config  # noqa: E402

from .ipc import IpcBus  # noqa: E402
from .r1_service import JOINT_ORDER  # noqa: E402

CFG = load_config()
HOME_Q_FILE: Path = CFG.paths.runtime.home_q_file   # same file as the original GUI

ARM_JOINT_NAMES = JOINT_ORDER[:10]   # left arm 5 + right arm 5 (no head/waist)
RETURN_MAX_STEPS = 60                # 60 × 33 ms ≈ 2 s, like the original
RETURN_TICK_S = 0.033


class HomeService:
    def __init__(self, bus: IpcBus, r1) -> None:
        """`r1` is the R1Service instance (main-process internal reference)."""
        self._bus = bus
        self._r1 = r1
        self._home_q: list[float] | None = None
        self._saved_home_waist: float | None = None
        self._return_lock = threading.Lock()
        self._returning = False
        self._load_home_file()
        self._register_ipc()

    def _register_ipc(self) -> None:
        b = self._bus
        b.register("home.save", self._on_save)
        b.register("home.go", self._on_go)
        b.register("home.get", self._on_get)

    # ---- persistence (mirrors the original _load_home_file / _set_home) ----
    def _load_home_file(self) -> None:
        """Read the persisted home pose at startup.  Both programs share the
        file, so a home set in the original GUI returns here too."""
        try:
            if not HOME_Q_FILE.exists():
                print("[HOME] no persisted home file — set one with 设置原点")
                return
            data = json.loads(HOME_Q_FILE.read_text(encoding="utf-8"))
            arm_q = data.get("arm_q")
            waist = data.get("waist_yaw")
            if not (isinstance(arm_q, list) and len(arm_q) == 10
                    and all(isinstance(v, (int, float)) for v in arm_q)):
                print(f"[HOME] home file arm_q invalid, ignored: {HOME_Q_FILE}")
                return
            self._home_q = [float(v) for v in arm_q]
            if isinstance(waist, (int, float)):
                self._saved_home_waist = float(waist)
            waist_str = (f"{self._saved_home_waist:.2f}"
                         if self._saved_home_waist is not None else "none")
            print(f"[HOME] loaded persisted home: "
                  f"L={[round(v, 2) for v in self._home_q[:5]]} "
                  f"R={[round(v, 2) for v in self._home_q[5:]]} "
                  f"waist={waist_str}")
        except Exception as exc:
            print(f"[HOME] failed to read home file (ignored): {exc}")

    def save(self) -> tuple[bool, str]:
        """记住当前真机位姿（双臂 10 关节 + 腰）为原点并持久化。"""
        state, reason = self._r1.fresh_state()
        if state is None:
            return False, reason
        self._home_q = [float(state[n]) for n in ARM_JOINT_NAMES]
        self._saved_home_waist = float(state.get("waist_yaw_joint", 0.0))
        try:
            HOME_Q_FILE.parent.mkdir(parents=True, exist_ok=True)
            HOME_Q_FILE.write_text(
                json.dumps(
                    {"arm_q": [round(v, 6) for v in self._home_q],
                     "waist_yaw": round(self._saved_home_waist, 6)},
                    ensure_ascii=False, indent=2),
                encoding="utf-8")
        except OSError as exc:
            return False, f"write failed: {exc}"
        print(f"[HOME] home set to current pose: "
              f"L={[round(v, 2) for v in self._home_q[:5]]} "
              f"R={[round(v, 2) for v in self._home_q[5:]]} "
              f"waist={self._saved_home_waist:.2f}")
        return True, f"home pose saved to {HOME_Q_FILE.name}"

    def go(self) -> tuple[bool, str]:
        """返回原点：2s smoothstep 插值回持久化位姿，回程中滑块跟随。"""
        if self._returning:
            return False, "return already in progress"
        if self._home_q is None:
            return False, "no home pose saved yet — click 设置原点 first"
        with self._return_lock:
            if self._returning:
                return False, "return already in progress"
            self._returning = True
        # Drive through R1Service so the velocity-limited ramp applies; enable
        # first if needed (triple-validated — never command from a dead bridge).
        if not self._r1.enabled:
            ok, reason, _ = self._r1.enable()
            if not ok:
                self._returning = False
                return False, reason
        snap = self._r1._on_snapshot({})
        positions = snap.get("positions") or {}
        start_q = [float(positions.get(n, 0.0)) for n in ARM_JOINT_NAMES]
        target_q = list(self._home_q)
        waist_restore = self._saved_home_waist is not None
        waist_target = (float(self._saved_home_waist)
                        if self._saved_home_waist is not None else 0.0)
        start_waist = float(positions.get("waist_yaw_joint", waist_target))
        print(f"[HOME] returning: L={[round(v, 2) for v in target_q[:5]]} "
              f"R={[round(v, 2) for v in target_q[5:]]} "
              f"waist={'restore' if waist_restore else 'hold'}")
        threading.Thread(target=self._return_tick_loop,
                         args=(start_q, target_q, start_waist,
                               waist_restore, waist_target),
                         name="home-return", daemon=True).start()
        return True, "returning to home pose"

    def _return_tick_loop(self, start_q: list[float], target_q: list[float],
                          start_waist: float, waist_restore: bool,
                          waist_target: float) -> None:
        """60 × 33 ms smoothstep, mirroring the original _pico_return_tick.
        Emits home.progress so the arm sliders follow the motion."""
        try:
            for steps in range(RETURN_MAX_STEPS):
                if not self._r1.enabled:
                    self._finish(False, "return aborted: R1 heartbeat lost "
                                        "(sync disabled)", "go")
                    return
                t = (steps + 1) / RETURN_MAX_STEPS
                alpha = t * t * (3 - 2 * t)
                targets = {name: start_q[i] + (target_q[i] - start_q[i]) * alpha
                           for i, name in enumerate(ARM_JOINT_NAMES)}
                if waist_restore:
                    targets["waist_yaw_joint"] = \
                        start_waist + (waist_target - start_waist) * alpha
                self._r1._on_set_targets({"targets": targets})
                self._bus.emit("home.progress",
                               {"percent": int(alpha * 100),
                                "positions": dict(targets)})
                time.sleep(RETURN_TICK_S)
            # land exactly on the stored pose
            final = {name: float(target_q[i])
                     for i, name in enumerate(ARM_JOINT_NAMES)}
            if waist_restore:
                final["waist_yaw_joint"] = float(waist_target)
            self._r1._on_set_targets({"targets": final})
            self._bus.emit("home.progress",
                           {"percent": 100, "positions": dict(final)})
            self._finish(True, "home reached", "go")
        except Exception as exc:
            self._finish(False, f"return failed: {exc}", "go")

    def _finish(self, ok: bool, message: str, op: str) -> None:
        self._returning = False
        self._bus.emit("home.status", {"ok": ok, "message": message, "op": op})
        print(f"[HOME] {'✓' if ok else '✗'} {message}")

    def get(self) -> dict:
        out = {"exists": self._home_q is not None,
               "file": HOME_Q_FILE.name}
        if self._home_q is not None:
            out["data"] = {"arm_q": list(self._home_q),
                           "waist_yaw": self._saved_home_waist}
        return out

    # ---- IPC ----
    def _on_save(self, _p: dict) -> dict:
        ok, msg = self.save()
        self._bus.emit("home.status", {"ok": ok, "message": msg, "op": "save"})
        return {"ok": ok, "message": msg}

    def _on_go(self, _p: dict) -> dict:
        ok, msg = self.go()
        if not ok:
            # on success the tick loop emits progress + the final status
            self._bus.emit("home.status",
                           {"ok": False, "message": msg, "op": "go"})
        return {"ok": ok, "message": msg}

    def _on_get(self, _p: dict) -> dict:
        return {"ok": True, **self.get()}
