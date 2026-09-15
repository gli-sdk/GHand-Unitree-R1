#!/usr/bin/env python3
"""Parcel Sorting GUI — entry point.

Run from the repo root:
    cd ~/R1Ghand && python3 scripts/parcel_sorting/main.py

Electron-style layout: main-process services (native: R1 SHM bridge, GHand5
EtherCAT, gst-launch cameras, error analysis) + a pure-Tk renderer, connected
only through the IpcBus.  Inherited feature set from
GHand-R1-real/control_r1ghand_gui_direct.py:
  * sync real R1 / connect both GHand5 hands (NIC refresh, bus scan,
    slave offset, right-hand-master rule)
  * quick presets (left open / right open)
  * dexterity test: 4-finger gentle curl, thumb untouched, per hand
  * R1 head camera streams (panorama / left / right)
  * head+waist calibration reference pose (save / go)
  * 设置原点 / 返回原点 (persistent home pose, ~2 s smooth return)
  * 13-DOF R1 sliders with velocity-limited ramp (no jerky motion)
  * error analysis — per-joint errors in EVERY hand state, English joint names
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from main_process.camera_service import CameraService
from main_process.error_service import ErrorService
from main_process.hand_service import HandService
from main_process.head_ref_service import HeadRefService
from main_process.home_service import HomeService
from main_process.ipc import IpcBus
from main_process.r1_service import R1Service
from renderer.app import ParcelSortingApp


def main() -> int:
    # ---- main process: native services ----
    bus = IpcBus()
    r1 = R1Service(bus)
    hand = HandService(bus)
    camera = CameraService(bus)
    HeadRefService(bus, r1)
    HomeService(bus, r1)
    ErrorService(bus, hand_status_cb=hand.get_status)

    # ---- renderer: Tk UI ----
    app = ParcelSortingApp(bus)
    try:
        app.run()
    finally:
        # graceful shutdown: stop cameras, take the arm bridge off active
        # mode, and drop the EtherCAT links so the hands power down
        camera.shutdown()
        r1.shutdown()
        hand.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
