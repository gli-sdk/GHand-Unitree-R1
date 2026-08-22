#!/usr/bin/env python3


from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config
CONFIG = load_config()

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

DEFAULT_STATE_FILE = CONFIG.paths.glove.state_file
STALE_TIMEOUT = CONFIG.teleop.glove.stale_timeout
WRITE_PERIOD = CONFIG.teleop.glove.write_period
ACTIVE_JOINTS = CONFIG.assets.hand_base_joints
INPUT_ALIASES = CONFIG.assets.glove_input_aliases


def write_state(path: Path, state: dict) -> None:

    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(state, ensure_ascii=False), encoding="utf-8")
    os.replace(tmp, path)


class GloveSide:


    def __init__(self, side: str) -> None:
        self.side = side
        self.joints: dict[str, float] = {}
        self.last_received = 0.0
        self.invalid_reason = ""

    def on_joint_state(self, msg: JointState) -> None:
        values: dict[str, float] = {}
        for name, position in zip(msg.name, msg.position):
            base = INPUT_ALIASES.get(name, name)
            if base not in ACTIVE_JOINTS:
                continue
            try:
                rad = float(position)
            except (TypeError, ValueError):
                continue
            if not math.isfinite(rad):
                continue
            values[base] = rad

        missing = [j for j in ACTIVE_JOINTS if j not in values]
        if missing:
            self.invalid_reason = "缺少关节: " + ", ".join(missing)
            return

        self.joints = values
        self.last_received = time.monotonic()
        self.invalid_reason = ""

    def tracking_valid(self, now: float) -> bool:
        return bool(self.joints) and (now - self.last_received) <= STALE_TIMEOUT

    def as_dict(self, now: float) -> dict:
        return {
            "tracking_valid": self.tracking_valid(now),
            "joints": dict(self.joints),
            "timestamp": self.last_received,
            "invalid_reason": self.invalid_reason,
        }


class GloveStateBridge(Node):
    def __init__(self, output: Path) -> None:
        super().__init__("r1_glove_state_bridge")
        self.output = output
        self.left = GloveSide("left")
        self.right = GloveSide("right")

        self.create_subscription(
            JointState, "/io_teleop/ghand5/joint_cmd_finger_left",
            self.left.on_joint_state, 10,
        )
        self.create_subscription(
            JointState, "/io_teleop/ghand5/joint_cmd_finger_right",
            self.right.on_joint_state, 10,
        )

        self._last_print = 0.0
        self.create_timer(WRITE_PERIOD, self._timer_cb)

    def _timer_cb(self) -> None:
        now = time.monotonic()
        state = {
            "left": self.left.as_dict(now),
            "right": self.right.as_dict(now),
            "glove_bridge_running": True,
            "timestamp": time.time(),
        }
        write_state(self.output, state)

        if now - self._last_print >= 3.0:
            self._last_print = now
            lv = self.left.tracking_valid(now)
            rv = self.right.tracking_valid(now)
            print(
                f"[glove_bridge] L:{'✓' if lv else '✗'}"
                f"{'' if lv or not self.left.invalid_reason else ' (' + self.left.invalid_reason + ')'}"
                f"  R:{'✓' if rv else '✗'}"
                f"{'' if rv or not self.right.invalid_reason else ' (' + self.right.invalid_reason + ')'}",
                flush=True,
            )


def main() -> int:
    parser = argparse.ArgumentParser(description="ghand-io 数据手套 → JSON 桥")
    parser.add_argument("--output", type=Path, default=DEFAULT_STATE_FILE)
    args = parser.parse_args()

    rclpy.init()
    node = GloveStateBridge(args.output)


    write_state(args.output, {
        "left": {"tracking_valid": False, "joints": {}, "timestamp": 0.0, "invalid_reason": ""},
        "right": {"tracking_valid": False, "joints": {}, "timestamp": 0.0, "invalid_reason": ""},
        "glove_bridge_running": True,
        "timestamp": time.time(),
    })

    print(f"[glove_bridge] 订阅 /io_teleop/ghand5/joint_cmd_finger_left|right → {args.output}", flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:

        write_state(args.output, {
            "left": {"tracking_valid": False, "joints": {}, "timestamp": 0.0, "invalid_reason": ""},
            "right": {"tracking_valid": False, "joints": {}, "timestamp": 0.0, "invalid_reason": ""},
            "glove_bridge_running": False,
            "timestamp": time.time(),
        })
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

