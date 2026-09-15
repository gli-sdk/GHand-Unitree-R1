"""GHand5 dexterous-hand service (main-process side) — a self-contained port of
HandHardwareManager from GHand-R1-real/hand_hardware.py (no imports from the
sibling script folders, per the parcel_sorting independence requirement).

All slow hardware ops run on a dedicated worker thread; the renderer is only
ever blocked for the duration of a queue.put().  Results come back as events.

Channels:
  hand.list_adapters   -> {ok, adapters:[{name, up}]}
  hand.get_config      -> {ok, adapter, slave_offset}
  hand.set_config      {adapter, slave_offset}   (recreates manager if changed)
  hand.scan            (async)  -> hand.op.done {op:"scan", data:{slaves,...}}
  hand.connect         {side}   (async)  -> hand.op.done
  hand.disconnect      {side}   (async)  -> hand.op.done
  hand.preset          {side, pose:"open"}  (async) -> hand.op.done
  hand.dexterity_test  {side}   (async; hand.test.progress events along the way)
  hand.abort_test      {side}
  hand.clear_faults    {side}   (async) -> hand.op.done
  hand.get_status      {side}   (sync cache read for the error service)
Events: hand.op.done {op, side, ok, message, data}, hand.test.progress {side, stage, message}
"""

from __future__ import annotations

import math
import os
import queue
import sys
import threading
import time
from pathlib import Path
from typing import Optional

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config  # noqa: E402

from .ipc import IpcBus  # noqa: E402

CFG = load_config()

GHAND_TPDO_SIZES: list[int] = CFG.hardware.tpdo_sizes
# First occurrence wins: config lists canonical names before the ff_/mf_/rf_/
# lf_ aliases that share the same GHand ids.
JOINT_BASE_TO_GHAND_ID: dict[str, int] = {
    k: int(v) for k, v in CFG.hardware.joint_base_to_ghand_id.items()}
GHAND_ID_TO_BASE: dict[int, str] = {}
for _base, _jid in JOINT_BASE_TO_GHAND_ID.items():
    GHAND_ID_TO_BASE.setdefault(_jid, _base)
JOINT_HW_LIMITS_DEG: dict[str, tuple[float, float]] = CFG.hardware.hw_limits_deg

# Gentle dexterity test: all four fingers curl a little, thumb untouched.
# pip a bit more than mcp; small angles only ("不用太过于弯曲").
TEST_NON_THUMB_CURL: dict[str, float] = {
    "index_pip": 0.55, "index_mcp": 0.42,
    "middle_pip": 0.55, "middle_mcp": 0.42,
    "ring_pip": 0.55, "ring_mcp": 0.42,
    "little_pip": 0.50, "little_mcp": 0.40,
}
TEST_SPEED, TEST_TORQUE = 40, 60      # low speed / low torque = gentle motion
TEST_CURL_HOLD = 1.5                  # s


def _load_hand_pose(pose: str) -> dict[str, float]:
    """Hand pose from config/r1_poses.yaml (all joints, left_/right_ prefixed)."""
    import yaml
    poses = yaml.safe_load(CFG.paths.package.poses_yaml.read_text())
    return dict(poses.get("hand_poses", {}).get(pose, {}))


def pose_for_side(pose_map: dict[str, float], side: str) -> dict[str, float]:
    prefix = "left_" if side == "left" else "right_"
    out: dict[str, float] = {}
    for name, rad in pose_map.items():
        if name.startswith(prefix):
            out[name[len(prefix):]] = float(rad)
    return out


# ---------------------------------------------------------------- hardware ---

class GHandHardwareManager:
    """Essential port of HandHardwareManager: scan / connect / disconnect /
    command / status.  Ring-buffer recording and adaptive grasp are dropped."""

    def __init__(self, adapter: str, slave_offset: int = 0) -> None:
        from ghand import CtrlMode, JointCommand, ProductType
        from ghand.ghand import CommType, GHand

        self._adapter = adapter
        self._slave_offset = slave_offset
        self._hands: dict[str, object] = {"left": None, "right": None}
        self._enabled: dict[str, bool] = {"left": False, "right": False}
        self._ka_threads: dict[str, object] = {}
        self._ka_stop: dict[str, object] = {}
        self._hand_feedback: dict[str, dict] = {}
        self._sub_ids: dict[str, object] = {}
        self._detected_hand_indices: Optional[list[int]] = None
        self._last_error: str = ""

    @property
    def adapter(self) -> str:
        return self._adapter

    @property
    def detected_indices(self) -> Optional[list[int]]:
        return self._detected_hand_indices

    def is_connected(self, side: str) -> bool:
        hand = self._hands.get(side)
        if hand is None:
            return False
        try:
            return hand.is_connected()
        except Exception:
            return False

    @staticmethod
    def scan_bus(adapter: str) -> dict:
        """pysoem bus scan; returns slaves + which indices look like GHand5."""
        import pysoem

        result: dict = {"ok": False, "slaves": [], "hand_indices": [],
                        "suggested_offset": 0, "error": None}
        master = pysoem.Master()
        master.in_op = False
        master.do_check_state = False
        try:
            master.open(adapter)
            if master.config_init() <= 0:
                result["error"] = "no slaves found"
                return result
            master.config_map()
            slaves: list[dict] = []
            hand_indices: list[int] = []
            for i, s in enumerate(master.slaves):
                try:
                    in_sz = len(s.input)
                except Exception:
                    in_sz = 0
                try:
                    out_sz = len(s.output)
                except Exception:
                    out_sz = 0
                slaves.append({
                    "index": i,
                    "name": getattr(s, "name", "") or "",
                    "man": int(getattr(s, "man", 0) or 0),
                    "product": int(getattr(s, "id", 0) or 0),
                    "input_size": in_sz,
                    "output_size": out_sz,
                    "state": int(getattr(s, "state", 0) or 0),
                })
                if in_sz in GHAND_TPDO_SIZES:
                    hand_indices.append(i)
            result["slaves"] = slaves
            result["hand_indices"] = hand_indices
            result["suggested_offset"] = hand_indices[0] if hand_indices else 0
            result["ok"] = True
            return result
        except Exception as exc:
            result["error"] = str(exc)
            return result
        finally:
            try:
                master.close()
            except Exception:
                pass

    def set_detected_hand_indices(self, indices: list[int]) -> None:
        self._detected_hand_indices = list(indices)

    def _auto_detect_hand_indices(self) -> Optional[list[int]]:
        scan = self.scan_bus(self._adapter)
        if not scan.get("ok") or not scan.get("hand_indices"):
            self._last_error = (f"no GHand5 found on bus {self._adapter} "
                                f"(expected input {GHAND_TPDO_SIZES} bytes)")
            return None
        return scan.get("hand_indices")

    def _resolve_slave_index(self, side: str, shared_master) -> Optional[int]:
        fallback = (1 if side == "left" else 2) + self._slave_offset - 1
        if shared_master is None and self._detected_hand_indices is None:
            self._detected_hand_indices = self._auto_detect_hand_indices()
        indices = self._detected_hand_indices
        if indices:
            pos = 0 if side == "left" else 1
            if pos < len(indices):
                return indices[pos]
            if len(indices) == 1:
                # Only one hand on the bus: use it for the requested side
                # (the connect() slave-occupancy guard below prevents ping-pong).
                return indices[0]
        return fallback

    def connect(self, side: str) -> bool:
        from ghand import JointCommand, ProductType
        from ghand.ghand import CommType, GHand

        self._last_error = ""
        if side not in ("left", "right"):
            raise ValueError("side must be 'left' or 'right'")
        if self._hands[side] is not None and self.is_connected(side):
            return True

        other_side = "right" if side == "left" else "left"
        other = self._hands.get(other_side)
        shared_master = None
        if other is not None:
            try:
                if other.is_connected():
                    shared_master = other._comm._client._master
            except Exception:
                pass

        slave_index = self._resolve_slave_index(side, shared_master)
        if slave_index is None:
            self._last_error = "cannot resolve slave index — no GHand5 on bus"
            return False

        if shared_master is not None:
            other_idx = getattr(other._comm._client, "slave_index", None)
            if other_idx is not None and slave_index == other_idx:
                self._last_error = (
                    f"slave {slave_index} is already used by the {other_side} "
                    "hand — only one hand is on the bus, connect just that side")
                return False
            try:
                hand = GHand(product_type=ProductType.G5,
                             comm_type=CommType.ETHERCAT)
                client = hand._comm._client
                if slave_index >= len(shared_master.slaves):
                    self._last_error = (f"slave {slave_index} out of range "
                                        f"(bus has {len(shared_master.slaves)} slaves)")
                    return False
                target_slave = shared_master.slaves[slave_index]
                if len(target_slave.input) not in GHAND_TPDO_SIZES:
                    self._last_error = (
                        f"slave {slave_index} is not a GHand5 "
                        f"(input={len(target_slave.input)} bytes)")
                    return False
                client._master = shared_master
                client._connected = True
                client._slave = target_slave
                client.slave_index = slave_index
                client._slave.is_lost = False
                client._process_data_valid = True
                # Share the master-side data lock so the proc thread's
                # send_processdata() and this client never tear a frame.
                client._data_lock = other._comm._client._data_lock
                hand._opened = True

                ka_stop = threading.Event()
                self._ka_stop[side] = ka_stop

                def _ka_loop(c=client, stop=ka_stop):
                    while not stop.is_set():
                        c._last_valid_process_data_time = time.monotonic()
                        time.sleep(0.05)

                ka_thread = threading.Thread(target=_ka_loop, daemon=True,
                                             name=f"ghand-keepalive-{side}")
                ka_thread.start()
                self._ka_threads[side] = ka_thread

                def _wkc_loop(c=other._comm._client, stop=ka_stop):
                    baseline = 0
                    wkc_hist: dict[int, int] = {}
                    samples = 0
                    last_report = time.monotonic()
                    while not stop.is_set():
                        try:
                            wkc = getattr(c, "_actual_wkc", 0)
                        except Exception:
                            time.sleep(0.01)
                            continue
                        samples += 1
                        wkc_hist[wkc] = wkc_hist.get(wkc, 0) + 1
                        baseline = max(baseline, wkc)
                        if time.monotonic() - last_report >= 10.0:
                            if samples:
                                drops = samples - wkc_hist.get(baseline, 0)
                                print(f"[WKC] {side}: samples={samples} "
                                      f"baseline={baseline} drops={drops} "
                                      f"({100.0 * drops / samples:.2f}%)", flush=True)
                            samples = 0
                            wkc_hist = {}
                            last_report = time.monotonic()
                        time.sleep(0.008)

                threading.Thread(target=_wkc_loop, daemon=True,
                                 name=f"ghand-wkc-{side}").start()

                self._hands[side] = hand
                self._enabled[side] = True
                try:
                    hand.fault_clearance()
                except Exception:
                    pass
                self._log_hand_identity(side, hand)
                print(f"[hand] {side} connected (slave {slave_index} on "
                      f"{self._adapter}, shared master)", flush=True)
                self._start_feedback_sub(side)
                return True
            except Exception as exc:
                self._last_error = f"{type(exc).__name__}: {exc}"
                return False

        try:
            hand = GHand(product_type=ProductType.G5,
                         comm_type=CommType.ETHERCAT)
            client = hand._comm._client
            client.slave_index = slave_index
            if not hand.open(self._adapter):
                self._last_error = ("open() failed — slave did not reach SAFEOP. "
                                    "Power-cycle the hand 24V and retry")
                return False
            if client.input_size not in GHAND_TPDO_SIZES:
                self._last_error = (f"slave {slave_index} is not a GHand5 "
                                    f"(input={client.input_size} bytes)")
                try:
                    hand.close()
                except Exception:
                    pass
                return False
            self._hands[side] = hand
            self._enabled[side] = True
            try:
                hand.fault_clearance()
            except Exception:
                pass
            self._log_hand_identity(side, hand)
            print(f"[hand] {side} connected (slave {slave_index} on "
                  f"{self._adapter})", flush=True)
            self._start_feedback_sub(side)
            return True
        except Exception as exc:
            self._last_error = f"{type(exc).__name__}: {exc}"
            return False

    def _log_hand_identity(self, side: str, hand) -> None:
        """Firmware hand_type: 1 = left, 2 = right. Warn on mismatch."""
        try:
            htype = hand.get_hand_type()
        except Exception:
            return
        expected = 1 if side == "left" else 2
        if htype in (1, 2) and htype != expected:
            print(f"[IDENT] WARNING: {side} slot reports hand_type={htype} "
                  f"(1=left, 2=right) — connected to the wrong side?", flush=True)

    def disconnect(self, side: str) -> None:
        hand = self._hands.get(side)
        if hand is None:
            return
        other_side = "right" if side == "left" else "left"
        other = self._hands.get(other_side)
        sharing = False
        try:
            if other is not None and other.is_connected():
                if (hand._comm._client._master is not None
                        and hand._comm._client._master is other._comm._client._master):
                    sharing = True
        except Exception:
            pass
        try:
            ka_stop = self._ka_stop.pop(side, None)
            if ka_stop is not None:
                ka_stop.set()
            self._ka_threads.pop(side, None)
            sub_id = self._sub_ids.pop(side, None)
            if sub_id is not None:
                try:
                    hand.unsubscribe(sub_id)
                except Exception:
                    pass
            self._hand_feedback.pop(side, None)
            if sharing:
                client = hand._comm._client
                client._slave = None
                client._connected = False
                client._process_data_valid = False
                print(f"[hand] {side} disconnected (shared master)", flush=True)
            else:
                hand.close()
                print(f"[hand] {side} disconnected", flush=True)
        except Exception as exc:
            print(f"[hand] error during {side} disconnect: {exc}", flush=True)
        finally:
            self._hands[side] = None
            self._enabled[side] = False

    def close_all(self) -> None:
        for side in ("right", "left"):
            if self._hands.get(side) is not None:
                self.disconnect(side)

    def rad_to_joint_commands(self, targets_rad: dict[str, float],
                              speed: int = 100, torque: int = 100) -> list:
        from ghand import JointCommand

        joints = []
        for base_name, joint_id in JOINT_BASE_TO_GHAND_ID.items():
            rad = targets_rad.get(base_name)
            if rad is None:
                continue
            deg = math.degrees(rad)
            limits = JOINT_HW_LIMITS_DEG.get(base_name)
            if limits:
                deg = max(limits[0], min(limits[1], deg))
            joints.append(JointCommand(id=joint_id, angle=deg,
                                       speed=speed, torque=torque))
        return joints

    def send_joint_targets(self, side: str, targets_rad: dict[str, float],
                           speed: int = 100, torque: int = 100) -> bool:
        hand = self._hands.get(side)
        if hand is None or not self._enabled.get(side, False):
            return False
        joints = self.rad_to_joint_commands(targets_rad, speed=speed, torque=torque)
        if not joints:
            return False
        try:
            result = hand.move_joints(joints)
        except RuntimeError as exc:
            print(f"[hand] {side} move_joints failed: {exc}", flush=True)
            self._enabled[side] = False
            return False
        return bool(result)

    def get_hand_status(self, side: str) -> dict | None:
        """Feedback-callback cache snapshot: state/error/temperature (hand-level
        ints) + joints (base name -> (state, error)) + ts."""
        return self._hand_feedback.get(side)

    def clear_hand_faults(self, side: str) -> bool:
        hand = self._hands.get(side)
        if hand is None:
            return False
        try:
            return bool(hand.fault_clearance())
        except Exception as exc:
            print(f"[hand] {side} fault_clearance failed: {exc}", flush=True)
            return False

    def _make_feedback_cb(self, side: str):
        def _on_data(data) -> None:
            jcache: dict[str, tuple[int, int]] = {}
            for jd in getattr(data, "joints", ()) or ():
                base = GHAND_ID_TO_BASE.get(int(jd.id))
                if base is not None:
                    try:
                        jcache[base] = (int(getattr(jd, "state", 0) or 0),
                                        int(getattr(jd, "error", 0) or 0))
                    except Exception:
                        pass
            hs = getattr(data, "hand", None)
            self._hand_feedback[side] = {
                "state": int(getattr(hs, "state", 0) or 0) if hs is not None else 0,
                "error": int(getattr(hs, "error", 0) or 0) if hs is not None else 0,
                "temperature": int(getattr(hs, "temperature", 0) or 0)
                               if hs is not None else 0,
                "joints": jcache,
                "ts": time.monotonic(),
            }
        return _on_data

    def _start_feedback_sub(self, side: str) -> None:
        hand = self._hands.get(side)
        if hand is None:
            return
        try:
            self._sub_ids[side] = hand.subscribe(self._make_feedback_cb(side))
            print(f"[hand] {side} joint feedback subscription active", flush=True)
        except Exception as exc:
            print(f"[hand] {side} subscribe failed: {exc}", flush=True)


# ----------------------------------------------------------------- service ---

def list_adapters() -> list[dict]:
    """NIC list from /sys/class/net (same idea as the original 网卡刷新)."""
    out: list[dict] = []
    try:
        names = sorted(os.listdir("/sys/class/net"))
    except OSError:
        return out
    for name in names:
        if not (name.startswith("en") or name.startswith("eth")):
            continue
        try:
            state = (Path("/sys/class/net") / name / "operstate").read_text().strip()
        except OSError:
            state = "unknown"
        out.append({"name": name, "up": state == "up"})
    return out


def default_adapter() -> str:
    """Prefer an up 'enx' USB adapter, then any up NIC, else config value."""
    ads = list_adapters()
    for pref in ("enx",):
        for a in ads:
            if a["up"] and a["name"].startswith(pref):
                return a["name"]
    for a in ads:
        if a["up"]:
            return a["name"]
    for a in ads:
        return a["name"]
    return CFG.hardware.adapter


class HandService:
    def __init__(self, bus: IpcBus) -> None:
        self._bus = bus
        self._q: "queue.Queue[tuple[str, dict]]" = queue.Queue()
        self._mgr: GHandHardwareManager | None = None
        self._adapter = default_adapter()
        self._slave_offset = int(CFG.hardware.slave_offset)
        self._test_stop = {"left": threading.Event(), "right": threading.Event()}
        self._test_running = {"left": False, "right": False}
        self._register_ipc()
        self._worker = threading.Thread(target=self._run, name="hand-service",
                                        daemon=True)
        self._worker.start()

    # ---- IPC surface ----
    def _register_ipc(self) -> None:
        b = self._bus
        b.register("hand.list_adapters", self._on_list_adapters)
        b.register("hand.get_config", self._on_get_config)
        b.register("hand.set_config", self._on_set_config)
        b.register("hand.scan", self._on_scan)
        b.register("hand.connect", lambda p: self._submit("connect", p))
        b.register("hand.disconnect", lambda p: self._submit("disconnect", p))
        b.register("hand.preset", lambda p: self._submit("preset", p))
        b.register("hand.dexterity_test", lambda p: self._submit("dexterity_test", p))
        b.register("hand.abort_test", self._on_abort_test)
        b.register("hand.clear_faults", lambda p: self._submit("clear_faults", p))
        b.register("hand.get_status", self._on_get_status)

    def _on_list_adapters(self, _p: dict) -> dict:
        return {"ok": True, "adapters": list_adapters()}

    def _on_get_config(self, _p: dict) -> dict:
        return {"ok": True, "adapter": self._adapter,
                "slave_offset": self._slave_offset}

    def _on_set_config(self, p: dict) -> dict:
        adapter = str(p.get("adapter") or self._adapter)
        try:
            offset = int(p.get("slave_offset", self._slave_offset))
        except (TypeError, ValueError):
            offset = self._slave_offset
        changed = (adapter != self._adapter) or (offset != self._slave_offset)
        self._adapter = adapter
        self._slave_offset = offset
        if changed and self._mgr is not None:
            # adapter change means the bus is different: tear everything down
            self._mgr.close_all()
            self._mgr = None
            self._bus.emit("hand.op.done", {"op": "reconfig", "side": "",
                                            "ok": True,
                                            "message": "adapter changed — hands "
                                                       "disconnected"})
        return {"ok": True}

    def _on_scan(self, _p: dict) -> dict:
        self._submit("scan", {})
        return {"ok": True, "pending": True}

    def _on_abort_test(self, p: dict) -> dict:
        side = p.get("side")
        if side in self._test_stop:
            self._test_stop[side].set()
        return {"ok": True}

    def _on_get_status(self, p: dict) -> dict:
        side = p.get("side")
        if self._mgr is None:
            return {"ok": True, "status": None}
        return {"ok": True, "status": self._mgr.get_hand_status(side)}

    def get_status(self, side: str) -> dict | None:
        """Direct access for the error service (main-process internal)."""
        return self._mgr.get_hand_status(side) if self._mgr else None

    def _submit(self, op: str, payload: dict) -> dict:
        self._q.put((op, payload))
        return {"ok": True, "pending": True}

    # ---- worker thread ----
    def _ensure_mgr(self) -> GHandHardwareManager:
        if self._mgr is None or self._mgr.adapter != self._adapter:
            if self._mgr is not None:
                self._mgr.close_all()
            self._mgr = GHandHardwareManager(self._adapter, self._slave_offset)
        return self._mgr

    def _run(self) -> None:
        while True:
            op, p = self._q.get()
            try:
                if op == "connect":
                    self._do_connect(p)
                elif op == "disconnect":
                    self._do_disconnect(p)
                elif op == "scan":
                    self._do_scan()
                elif op == "preset":
                    self._do_preset(p)
                elif op == "dexterity_test":
                    self._do_dexterity_test(p)
                elif op == "clear_faults":
                    self._do_clear_faults(p)
            except Exception as exc:
                self._bus.emit("hand.op.done",
                               {"op": op, "side": p.get("side", ""), "ok": False,
                                "message": f"{type(exc).__name__}: {exc}"})

    def _done(self, op: str, side: str, ok: bool, message: str, data=None) -> None:
        self._bus.emit("hand.op.done",
                       {"op": op, "side": side, "ok": ok,
                        "message": message, "data": data})

    # ---- ops ----
    def _do_connect(self, p: dict) -> None:
        side = p.get("side")
        mgr = self._ensure_mgr()
        if mgr.is_connected(side):
            self._done("connect", side, True, "already connected")
            return
        # right-hand-master rule: a fresh right connection owns the master,
        # the left hand re-attaches as a shared-master client
        if side == "right" and mgr.is_connected("left"):
            mgr.disconnect("left")
            ok = mgr.connect("right")
            if ok and not mgr.is_connected("left"):
                mgr.connect("left")   # best effort re-attach
        else:
            ok = mgr.connect(side)
        if ok:
            self._done("connect", side, True, f"{side} hand connected")
        else:
            self._done("connect", side, False, mgr._last_error or "connect failed")

    def _do_disconnect(self, p: dict) -> None:
        side = p.get("side")
        self._test_stop[side].set()
        if self._mgr is not None:
            self._mgr.disconnect(side)
        self._done("disconnect", side, True, f"{side} hand disconnected")

    def _do_scan(self) -> None:
        mgr = self._ensure_mgr()
        scan = mgr.scan_bus(self._adapter)
        if scan.get("ok"):
            mgr.set_detected_hand_indices(scan.get("hand_indices") or [])
            self._slave_offset = scan.get("suggested_offset") or 0
            mgr._slave_offset = self._slave_offset
            summary = "  ".join(
                f"[{s['index']}]{s['name'] or '?'}"
                f"(in={s['input_size']},state={s['state']})"
                for s in scan.get("slaves", []))
            hands = scan.get("hand_indices") or []
            msg = (f"bus slaves: {summary} | hands at {hands} "
                   f"| suggested offset {scan.get('suggested_offset')}")
            self._done("scan", "", True, msg, data=scan)
        else:
            self._done("scan", "", False, f"scan failed: {scan.get('error')}")

    def _do_preset(self, p: dict) -> None:
        side = p.get("side")
        pose = p.get("pose", "open")
        mgr = self._ensure_mgr()
        if not mgr.is_connected(side):
            self._done("preset", side, False, f"{side} hand not connected")
            return
        targets = pose_for_side(_load_hand_pose(pose), side)
        if not targets:
            self._done("preset", side, False, f"unknown pose '{pose}'")
            return
        ok = mgr.send_joint_targets(side, targets)
        self._done("preset", side, ok,
                   f"{side} hand preset '{pose}' sent"
                   if ok else f"{side} hand preset failed (link lost?)")

    def _do_clear_faults(self, p: dict) -> None:
        side = p.get("side")
        if self._mgr is None:
            self._done("clear_faults", side, False, "no manager")
            return
        ok = self._mgr.clear_hand_faults(side)
        self._done("clear_faults", side, ok,
                   f"{side} hand faults cleared" if ok
                   else f"{side} hand not connected or clear failed")

    def _do_dexterity_test(self, p: dict) -> None:
        side = p.get("side")
        if side not in self._test_stop:
            self._done("dexterity_test", side, False, "bad side")
            return
        if self._test_running[side]:
            self._done("dexterity_test", side, False, "test already running")
            return
        self._test_running[side] = True
        stop = self._test_stop[side]
        stop.clear()
        try:
            self._run_dexterity_test(side, stop)
        finally:
            self._test_running[side] = False

    def _progress(self, side: str, stage: str, message: str) -> None:
        self._bus.emit("hand.test.progress",
                       {"side": side, "stage": stage, "message": message})

    def _interruptible_sleep(self, stop: threading.Event,
                             seconds: float) -> bool:
        """Sleep in small slices; returns False if aborted."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:
            if stop.is_set():
                return False
            time.sleep(0.05)
        return not stop.is_set()

    def _run_dexterity_test(self, side: str, stop: threading.Event) -> None:
        """Gentle non-thumb curl test: open → curl four fingers a little →
        hold → release.  Thumb joints are never touched."""
        mgr = self._ensure_mgr()
        if not mgr.is_connected(side):
            self._done("dexterity_test", side, False, f"{side} hand not connected")
            return

        open_map = pose_for_side(_load_hand_pose("open"), side)
        curl_map = dict(open_map)
        curl_map.update(TEST_NON_THUMB_CURL)

        def send(targets: dict[str, float]) -> bool:
            return mgr.send_joint_targets(side, targets,
                                          speed=TEST_SPEED, torque=TEST_TORQUE)

        self._progress(side, "open", "opening hand (all fingers)")
        if not send(open_map):
            self._done("dexterity_test", side, False, "open command failed")
            return
        if not self._interruptible_sleep(stop, 1.2):
            self._done("dexterity_test", side, True, "test aborted during open")
            return

        self._progress(side, "curl", "curling 4 fingers (thumb untouched, gentle)")
        if not send(curl_map):
            self._done("dexterity_test", side, False, "curl command failed")
            return
        if not self._interruptible_sleep(stop, TEST_CURL_HOLD):
            send(open_map)   # release back to open on abort
            self._done("dexterity_test", side, True, "test aborted — released to open")
            return

        self._progress(side, "release", "releasing back to open")
        if not send(open_map):
            self._done("dexterity_test", side, False, "release command failed")
            return
        self._done("dexterity_test", side, True,
                   f"{side} hand dexterity test done (curl → hold → open)")

    def shutdown(self) -> None:
        for side in ("left", "right"):
            self._test_stop[side].set()
        if self._mgr is not None:
            self._mgr.close_all()
