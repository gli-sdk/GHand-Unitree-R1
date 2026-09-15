"""Head + waist calibration reference position (main-process side), ported from
the 标定参考位 panel of control_r1ghand_gui_direct.py.

Save: remember the current REAL head_pitch / head_yaw / waist_yaw (read from
      the bridge state shm — not from slider targets) into head_ref.json.
Go:   command head + waist back to the reference (requires R1 sync enabled;
      goes through R1Service targets so the velocity-limited ramp applies).

The file lives inside this package (data/head_ref.json) to keep the
parcel_sorting folder self-contained; the original wrote into
GHand-R1-real/hand_eye_calib/calib/head_ref.json.

Channels:
  head_ref.save -> {ok, message}
  head_ref.go   -> {ok, message}
  head_ref.get  -> {ok, exists, data}
Events: head_ref.status {ok, message, op}  (op = "save" | "go")
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

from .ipc import IpcBus

DATA_DIR = Path(__file__).resolve().parent.parent / "data"
HEAD_REF_FILE = DATA_DIR / "head_ref.json"


class HeadRefService:
    def __init__(self, bus: IpcBus, r1) -> None:
        """`r1` is the R1Service instance (main-process internal reference)."""
        self._bus = bus
        self._r1 = r1
        self._register_ipc()

    def _register_ipc(self) -> None:
        b = self._bus
        b.register("head_ref.save", self._on_save)
        b.register("head_ref.go", self._on_go)
        b.register("head_ref.get", self._on_get)

    def _emit(self, ok: bool, message: str, op: str = "") -> None:
        self._bus.emit("head_ref.status",
                       {"ok": ok, "message": message, "op": op})

    # ---- ops ----
    def save(self) -> tuple[bool, str]:
        state = self._r1.read_state()
        if state is None:
            return False, "cannot read real robot state — is the bridge running?"
        p = float(state["head_pitch_joint"])
        y = float(state["head_yaw_joint"])
        w = float(state["waist_yaw_joint"])
        try:
            DATA_DIR.mkdir(parents=True, exist_ok=True)
            HEAD_REF_FILE.write_text(json.dumps(
                {"head_pitch": p, "head_yaw": y, "waist_yaw": w,
                 "ts": time.strftime("%Y-%m-%d %H:%M:%S")},
                ensure_ascii=False, indent=2))
        except OSError as exc:
            return False, f"save failed: {exc}"
        msg = (f"reference saved: p={math.degrees(p):+.1f}° "
               f"y={math.degrees(y):+.1f}° w={math.degrees(w):+.1f}° "
               f"→ {HEAD_REF_FILE.name}")
        print(f"[HEAD REF] {msg}", flush=True)
        return True, msg

    def go(self) -> tuple[bool, str]:
        if not self._r1.enabled:
            return False, "please enable 同步真机 R1 first"
        if not HEAD_REF_FILE.exists():
            return False, "no reference saved yet — click save first"
        try:
            d = json.loads(HEAD_REF_FILE.read_text(encoding="utf-8"))
            p = float(d["head_pitch"])
            y = float(d["head_yaw"])
            w = float(d["waist_yaw"]) if "waist_yaw" in d else None
        except (OSError, ValueError, KeyError) as exc:
            return False, f"reference file parse failed: {exc}"
        limits = self._r1._limits
        lp, hp = limits.get("head_pitch_joint", (-3.14, 3.14))
        ly, hy = limits.get("head_yaw_joint", (-3.14, 3.14))
        targets = {
            "head_pitch_joint": max(lp, min(hp, p)),
            "head_yaw_joint": max(ly, min(hy, y)),
        }
        if w is not None:
            lw, hw = limits.get("waist_yaw_joint", (-3.14, 3.14))
            targets["waist_yaw_joint"] = max(lw, min(hw, w))
        self._r1._on_set_targets({"targets": targets})
        w_txt = f" w={math.degrees(w):+.1f}°" if w is not None else ""
        msg = (f"moving to reference: p={math.degrees(p):+.1f}° "
               f"y={math.degrees(y):+.1f}°{w_txt}")
        print(f"[HEAD REF] {msg}", flush=True)
        return True, msg

    def get(self) -> dict:
        if not HEAD_REF_FILE.exists():
            return {"exists": False}
        try:
            d = json.loads(HEAD_REF_FILE.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return {"exists": False}
        return {"exists": True, "data": d}

    # ---- IPC ----
    def _on_save(self, _p: dict) -> dict:
        ok, msg = self.save()
        self._emit(ok, msg, "save")
        return {"ok": ok, "message": msg}

    def _on_go(self, _p: dict) -> dict:
        ok, msg = self.go()
        self._emit(ok, msg, "go")
        return {"ok": ok, "message": msg}

    def _on_get(self, _p: dict) -> dict:
        return {"ok": True, **self.get()}
