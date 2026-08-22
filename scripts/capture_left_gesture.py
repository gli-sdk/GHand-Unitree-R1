#!/usr/bin/env python3


from __future__ import annotations

import json
import math
import mmap
import os
import struct
import sys
import time
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import numpy as np
from r1_a5_ik_official import PicoR1DualArmIK

PICO_STATE_FILE = Path("/tmp/r1_pico_state.json")
SHM_STATE_NAME = "/r1ghand_bridge_state"
DATA_TIMEOUT = 0.5


LEFT_NAMES = ["左肩pitch", "左肩roll", "左肩yaw", "左肘", "左腕roll"]


def read_pico() -> dict | None:
    try:
        if not PICO_STATE_FILE.is_file():
            return None
        s = json.loads(PICO_STATE_FILE.read_text(encoding="utf-8"))
        if time.time() - s.get("timestamp", 0) > DATA_TIMEOUT:
            return None
        return s
    except Exception:
        return None


_state_mm = None


def read_feedback() -> list[float] | None:
    global _state_mm
    try:
        if _state_mm is None:
            fd = os.open("/dev/shm" + SHM_STATE_NAME, os.O_RDONLY)
            _state_mm = mmap.mmap(fd, 52, mmap.MAP_SHARED, mmap.PROT_READ)
        _state_mm.seek(0)
        vals = struct.unpack("f" * 13, _state_mm.read(52))

        if all(abs(v) < 1e-6 for v in vals):
            return None
        return list(vals)
    except Exception:
        return None


def fmt_deg(rad):
    return f"{math.degrees(rad):+7.1f}°"


def main() -> int:
    print("[capture] 初始化 IK 求解器（CasADi+IPOPT，首次几秒）...")
    ik = PicoR1DualArmIK()
    print("[capture] 就绪。握把激活【左手】后开始做动作，Ctrl+C 退出。\n")

    last_print = 0.0
    last_left_vals = None
    last_dpico = None

    try:
        while True:
            now = time.time()
            pico = read_pico()
            fb = read_feedback()
            current = fb[:10] if (fb is not None and len(fb) == 13) else [0.0] * 10

            left = pico.get("left", {}) if pico else {}
            l_active = bool(left.get("tracking_valid") and left.get("active"))
            l_pos = left.get("position") or [0.0, 0.0, 0.0]


            dpico = None
            if l_active:
                r = ik.update(current, pico)
                sol = r.get("left")
                if sol is not None:
                    last_left_vals = sol
                    a = ik._left_anchor_pico_pos
                    if a is not None:
                        dpico = [l_pos[0] - a[0], l_pos[1] - a[1], l_pos[2] - a[2]]
                        last_dpico = dpico

            if now - last_print >= 1.0:
                last_print = now
                if not l_active:
                    print(f"[{time.strftime('%H:%M:%S')}] 左手未激活(握把激活后开始) "
                          f"当前左roll反馈={fmt_deg(current[1])}")
                else:
                    dstr = ""
                    if dpico is not None:
                        dstr = (f"  手柄位移dPico=[x{dpico[0]:+.3f}, y{dpico[1]:+.3f}, "
                                f"z{dpico[2]:+.3f}]  (x负=外展动roll / y正=上抬动pitch)")
                    print(f"[{time.strftime('%H:%M:%S')}] 左手激活：")
                    if last_left_vals is not None:
                        for nm, v in zip(LEFT_NAMES, last_left_vals):
                            mark = "  <== 左肩ROLL" if nm == "左肩roll" else ""
                            print(f"     {nm:9s} 目标 {fmt_deg(v)}{mark}")
                    print("    " + dstr)

            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\n[capture] 结束。")
        if last_left_vals is not None:
            print("[capture] 最后解算出的左臂 5 关节目标角（去 GUI 滑块照着滑）：")
            for nm, v in zip(LEFT_NAMES, last_left_vals):
                print(f"    {nm:9s} = {math.degrees(v):+7.1f}°  ({v:+.4f} rad)")
            if last_dpico is not None:
                d = last_dpico
                print(f"[capture] 对应手柄位移 dPico=[{d[0]:+.3f},{d[1]:+.3f},{d[2]:+.3f}]")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())

