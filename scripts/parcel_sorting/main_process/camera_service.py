"""R1 head-camera video streams (main-process side) — launches gst-launch-1.0
pipelines per stream, ported from control_r1ghand_gui_direct.py.

Streams (same ports as the original GUI):
  img   5001  UDP 192.168.x.x → gst udpsrc → h264 → videoconvert → (clockwise flip)
  left  5002  right 5003

Each pipeline runs as its own process group so it can be killed cleanly with
SIGINT → SIGKILL fallback.

Channels:
  camera.start {name} -> {ok, message}
  camera.stop  {name} -> {ok, message}
  camera.stop_all
  camera.get_state -> {streams: {name: {running, pid}}}
Events: camera.state {name, running, message}
"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import threading
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config  # noqa: E402

from .ipc import IpcBus  # noqa: E402

CFG = load_config()

VIDEO_PORT = {"img": 5001, "left": 5002, "right": 5003}
FLIP_OPT = {"img": "videoflip method=clockwise ! ",   # panorama comes in sideways
            "left": "", "right": ""}


class CameraService:
    def __init__(self, bus: IpcBus) -> None:
        self._bus = bus
        self._procs: dict[str, subprocess.Popen] = {}
        self._lock = threading.Lock()
        self._register_ipc()

    def _register_ipc(self) -> None:
        b = self._bus
        b.register("camera.start", self._on_start)
        b.register("camera.stop", self._on_stop)
        b.register("camera.stop_all", self._on_stop_all)
        b.register("camera.get_state", self._on_get_state)

    # ---- helpers ----
    @staticmethod
    def _pipeline(name: str) -> str:
        port = VIDEO_PORT[name]
        flip = FLIP_OPT[name]
        return (
            f"gst-launch-1.0 udpsrc port={port} ! "
            "application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,"
            "payload=96 ! rtph264depay ! avdec_h264 ! videoconvert ! "
            f"{flip}textoverlay text=\"R1 {name}\" valignment=top halignment=left "
            "font-desc=\"Sans 20\" ! autovideosink sync=false"
        )

    def _emit(self, name: str, running: bool, message: str) -> None:
        self._bus.emit("camera.state",
                       {"name": name, "running": running, "message": message})

    def start(self, name: str) -> tuple[bool, str]:
        if name not in VIDEO_PORT:
            return False, f"unknown stream '{name}'"
        with self._lock:
            proc = self._procs.get(name)
            if proc is not None and proc.poll() is None:
                return True, f"{name} stream already running (pid {proc.pid})"
            cmd = self._pipeline(name)
            try:
                proc = subprocess.Popen(cmd, shell=True,
                                        start_new_session=True,
                                        stdout=subprocess.DEVNULL,
                                        stderr=subprocess.DEVNULL)
            except FileNotFoundError:
                return False, "gst-launch-1.0 not found — install gstreamer"
            except Exception as exc:
                return False, f"{type(exc).__name__}: {exc}"
            self._procs[name] = proc
        self._emit(name, True, f"{name} stream started (pid {proc.pid})")
        return True, f"{name} stream started (pid {proc.pid})"

    def stop(self, name: str) -> tuple[bool, str]:
        with self._lock:
            proc = self._procs.pop(name, None)
        if proc is None:
            return True, f"{name} stream not running"
        if proc.poll() is None:
            try:
                # whole process group: SIGINT first, SIGKILL fallback
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    proc.wait(timeout=1.0)
            except (ProcessLookupError, PermissionError, OSError):
                pass
        self._emit(name, False, f"{name} stream stopped")
        return True, f"{name} stream stopped"

    def stop_all(self) -> None:
        for name in list(self._procs.keys()):
            self.stop(name)

    def get_state(self) -> dict[str, dict]:
        with self._lock:
            return {name: {"running": p.poll() is None, "pid": p.pid}
                    for name, p in self._procs.items()}

    # ---- IPC ----
    def _on_start(self, p: dict) -> dict:
        ok, msg = self.start(str(p.get("name") or ""))
        return {"ok": ok, "message": msg}

    def _on_stop(self, p: dict) -> dict:
        ok, msg = self.stop(str(p.get("name") or ""))
        return {"ok": ok, "message": msg}

    def _on_stop_all(self, _p: dict) -> dict:
        self.stop_all()
        return {"ok": True}

    def _on_get_state(self, _p: dict) -> dict:
        return {"ok": True, "streams": self.get_state()}

    def shutdown(self) -> None:
        self.stop_all()
