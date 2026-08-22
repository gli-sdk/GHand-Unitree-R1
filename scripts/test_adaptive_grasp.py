#!/usr/bin/env python3

from __future__ import annotations

import logging
import sys
from pathlib import Path

logging.basicConfig(level=logging.INFO,
                    format="%(asctime)s [%(levelname)s] %(message)s")


sys.path.insert(0, str(Path(__file__).resolve().parent))
from hand_hardware import HandHardwareManager

OBJECT_NAME = sys.argv[1] if len(sys.argv) > 1 else "cyclinder_piece"
HOLD_TIME_S = 5.0


def main():
    print(f"Adaptive grasp test: object={OBJECT_NAME}, hold={HOLD_TIME_S}s")
    mgr = HandHardwareManager(adapter="eno1")

    if not mgr.connect("left"):
        print("FAIL: couldn't connect left hand")
        return 1

    info = mgr.get_device_info("left")
    print(f"Device: {info['name']} | {info['hand_type']} | FW {info['firmware']}")

    print("Starting adaptive grasp (blocking)...")
    result = mgr.adaptive_grasp("left", object_name=OBJECT_NAME, hold_time_s=HOLD_TIME_S)

    print(f"\nResult: {result}")
    mgr.close_all()

    if result["ok"]:
        print("PASS")
        return 0
    else:
        print(f"FAIL: {result.get('error', 'unknown')}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

