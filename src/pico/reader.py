#!/usr/bin/env python3


from __future__ import annotations

import argparse
import json
import math
import os
import select
import sys
import time
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config
CONFIG = load_config()

DEFAULT_STATE_FILE = CONFIG.paths.pico.state_file
CMD_FILE = CONFIG.paths.pico.cmd_file
GRIP_PRESS_THRESHOLD = CONFIG.teleop.pico.grip_press_threshold
GRIP_RELEASE_THRESHOLD = CONFIG.teleop.pico.grip_release_threshold
TRACKING_TIMEOUT_SECONDS = CONFIG.teleop.pico.tracking_timeout
PRINT_INTERVAL_SECONDS = CONFIG.teleop.pico.print_interval
BOTH_ARM_DELAY = CONFIG.teleop.pico.both_arm_delay


def decode_json(value):

    for _ in range(4):
        if not isinstance(value, str):
            break
        value = value.strip()
        if not value or value[0] not in "[{":
            break
        try:
            value = json.loads(value)
        except json.JSONDecodeError:
            break
    return value


def normalize_quaternion_xyzw(value):

    try:
        quat = [float(c) for c in value]
    except (TypeError, ValueError):
        return None
    if len(quat) != 4 or not all(math.isfinite(c) for c in quat):
        return None
    norm = math.sqrt(sum(c * c for c in quat))
    if norm < 1e-8:
        return None
    return [c / norm for c in quat]


def parse_pose(value):

    value = decode_json(value)
    if isinstance(value, str):
        raw = value.split(",")
    elif isinstance(value, (list, tuple)):
        raw = value
    else:
        return None
    try:
        pose = [float(item) for item in raw[:7]]
    except (TypeError, ValueError):
        return None
    if len(pose) != 7 or not all(math.isfinite(item) for item in pose):
        return None
    if normalize_quaternion_xyzw(pose[3:7]) is None:
        return None
    return pose


def parse_scalar(value):

    if isinstance(value, bool):
        return 1.0 if value else 0.0
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


def parse_controller_state(raw_line: str) -> dict | None:

    start = raw_line.find("{")
    if start < 0:
        return None

    try:
        outer = json.loads(raw_line[start:])
    except json.JSONDecodeError:
        return None

    if outer.get("functionName") != "Tracking":
        return None

    data = decode_json(outer.get("value", {}))
    if not isinstance(data, dict):
        return None


    head_root = None
    for key in ("Head", "head", "Headset", "headset"):
        if key in data:
            head_root = decode_json(data.get(key))
            break

    head_quat = None
    head_pos = None
    head_pose = None
    if head_root is not None:
        if isinstance(head_root, dict):
            for key in ("pose", "p", "headPose", "head_pose"):
                if key in head_root:
                    head_pose = parse_pose(head_root.get(key))
                    break
        else:
            head_pose = parse_pose(head_root)
        if head_pose is not None:
            head_pos = head_pose[:3]
            head_quat = normalize_quaternion_xyzw(head_pose[3:7])


    controller_root = decode_json(data.get("Controller"))
    if not isinstance(controller_root, dict):
        return None

    result = {
        "left": {"tracking_valid": False},
        "right": {"tracking_valid": False},
        "head_orientation": head_quat,
        "head_position": head_pos,
        "timestamp": time.time(),
    }

    for side in ("left", "right"):
        hand_keys = (
            f"{side}Controller",
            f"{side}_controller",
            side,
            side.capitalize(),
        )
        ctrl = None
        for key in hand_keys:
            candidate = decode_json(controller_root.get(key))
            if isinstance(candidate, dict):
                ctrl = candidate
                break

        if ctrl is None:
            continue

        pose = parse_pose(ctrl.get("pose", ctrl.get("p")))
        grip = parse_scalar(ctrl.get("grip"))

        if pose is None:
            continue


        thumb_xy = None
        thumb_touch = False


        for ts_key in ("thumbstick", "ThumbStick", "thumbStick",
                       "joystick", "Joystick", "primary2DAxis"):
            ts_raw = decode_json(ctrl.get(ts_key))
            if ts_raw is None:
                ts_raw = ctrl.get(ts_key)
            if ts_raw is None:
                continue
            if isinstance(ts_raw, (list, tuple)) and len(ts_raw) >= 2:
                thumb_xy = [float(ts_raw[0]), float(ts_raw[1])]
                break
            elif isinstance(ts_raw, dict):
                thumb_xy = [float(ts_raw.get("x", 0)), float(ts_raw.get("y", 0))]
                break


        if thumb_xy is None:
            ax = parse_scalar(ctrl.get("axisX"))
            ay = parse_scalar(ctrl.get("axisY"))
            if ax is not None and ay is not None:
                thumb_xy = [ax, ay]


        for touch_key in ("thumbstickTouch", "ThumbStickTouch",
                          "axisClick", "thumbstickClick", "ThumbStickClick"):
            touch_val = ctrl.get(touch_key)
            if touch_val is not None:
                thumb_touch = bool(touch_val)
                break

        if not thumb_touch and thumb_xy is not None:
            if abs(thumb_xy[0]) > 0.01 or abs(thumb_xy[1]) > 0.01:
                thumb_touch = True


        a_btn = bool(ctrl.get("primaryButton", False))
        b_btn = bool(ctrl.get("secondaryButton", False))
        trigger = parse_scalar(ctrl.get("trigger"))

        result[side] = {
            "position": pose[:3],
            "orientation": normalize_quaternion_xyzw(pose[3:7]),
            "grip": grip if grip is not None else 0.0,
            "trigger": trigger if trigger is not None else 0.0,
            "tracking_valid": True,
            "thumbstick": thumb_xy if thumb_xy is not None else [0.0, 0.0],
            "thumbstick_touch": thumb_touch,
            "a_button": a_btn,
            "b_button": b_btn,
        }


        if side == "left":
            result[side]["x_button"] = a_btn
            result[side]["y_button"] = b_btn

    return result


_write_fallback_reported = False


def write_state(path: Path, state: dict) -> None:
    global _write_fallback_reported

    tmp = path.with_suffix(".tmp")
    with tmp.open("w", encoding="utf-8") as f:
        json.dump(state, f, ensure_ascii=False)
    try:
        os.replace(tmp, path)
        return
    except PermissionError as exc:
        # Sticky /tmp: rename over a file owned by another user fails with
        # EPERM even at 666 (e.g. leftover from a previous `sudo` run of this
        # script). Fall back to an in-place write; atomicity is lost but the
        # reader keeps publishing.
        if not _write_fallback_reported:
            _write_fallback_reported = True
            print(f"[pico_dual] replace {path} denied ({exc}); writing in place "
                  f"— run `sudo rm {path}` to restore atomic rename", flush=True)
    try:
        with path.open("w", encoding="utf-8") as f:
            json.dump(state, f, ensure_ascii=False)
    except PermissionError:
        print(f"[pico_dual] cannot write {path} at all — remove it manually: "
              f"sudo rm {path}", flush=True)
        raise


def read_cmd() -> str | None:

    try:
        if CMD_FILE.is_file():
            data = json.loads(CMD_FILE.read_text(encoding="utf-8"))
            return data.get("action")
    except Exception:
        pass
    return None


def ack_cmd() -> None:

    try:
        CMD_FILE.write_text(json.dumps({"action": None}), encoding="utf-8")
    except Exception:
        pass


class GripToggle:
    def __init__(self):
        self.enabled = False
        self.button_down = False
        self.press_armed = False

    def update(self, grip: float) -> bool | None:

        if self.button_down:
            if grip <= GRIP_RELEASE_THRESHOLD:
                self.button_down = False
                self.press_armed = True
            return None
        if grip <= GRIP_RELEASE_THRESHOLD:
            self.press_armed = True
            return None
        if self.press_armed and grip >= GRIP_PRESS_THRESHOLD:
            self.button_down = True
            self.press_armed = False
            self.enabled = not self.enabled
            return self.enabled
        return None

    def reset(self):
        self.__init__()


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Pico Dual-Controller Reader for R1 Teleop"
    )
    parser.add_argument(
        "--output", type=Path, default=DEFAULT_STATE_FILE,
        help="Output state JSON file")
    parser.add_argument(
        "--activation", choices=("toggle", "grip"), default="toggle",
        help="Activation mode: toggle (press grip to toggle) or grip (hold to move)")
    args = parser.parse_args()

    print(f"[pico_dual] Starting, output={args.output}, activation={args.activation}",
          flush=True)
    print("[pico_dual] Reading ConsoleDemo JSON from stdin...", flush=True)
    print("[pico_dual] Requires PICO Tracking: Head ON, Controller ON, Hand OFF, Send ON",
          flush=True)


    left_toggle = GripToggle()
    right_toggle = GripToggle()
    last_valid_time = 0.0
    last_print_time = 0.0
    arm_both_at = None
    running = True
    # Runtime-switchable activation mode; starts from --activation and is
    # changed by the arm_grip / arm_both / hold_both commands below.
    activation_mode = args.activation


    write_state(args.output, {
        "left": {"tracking_valid": False},
        "right": {"tracking_valid": False},
        "head_orientation": None,
        "head_position": None,
        "timestamp": time.time(),
        "pico_bridge_running": True,
    })

    try:
        while running:

            if read_cmd() == "hold_both":
                if left_toggle.enabled:
                    print("[pico_dual] left controller HOLD", flush=True)
                if right_toggle.enabled:
                    print("[pico_dual] right controller HOLD", flush=True)
                left_toggle.reset()
                right_toggle.reset()
                arm_both_at = None
                activation_mode = "toggle"
                ack_cmd()

            if read_cmd() == "arm_grip":
                activation_mode = "grip"
                print("[pico_dual] grip activation mode — hold grip to move", flush=True)
                ack_cmd()

            if read_cmd() == "arm_both":
                activation_mode = "toggle"
                arm_both_at = time.monotonic()
                print(f"[pico_dual] both controllers arming — ACTIVE in {BOTH_ARM_DELAY:.0f}s ...",
                      flush=True)
                ack_cmd()

            ready, _, _ = select.select([sys.stdin], [], [], 0.05)
            now = time.monotonic()

            if arm_both_at is not None and (now - arm_both_at) >= BOTH_ARM_DELAY:
                if not left_toggle.enabled:
                    left_toggle.enabled = True
                    print("[pico_dual] left controller ACTIVE", flush=True)
                if not right_toggle.enabled:
                    right_toggle.enabled = True
                    print("[pico_dual] right controller ACTIVE", flush=True)
                arm_both_at = None

            if ready:
                raw_line = sys.stdin.readline()
                if raw_line == "":
                    print("[pico_dual] stdin closed — exiting", flush=True)
                    break

                state = parse_controller_state(raw_line)
                if state is None:
                    continue

                last_valid_time = now


                for side in ("left", "right"):
                    ctrl = state[side]
                    if not ctrl.get("tracking_valid"):
                        if side == "left":
                            left_toggle.reset()
                        else:
                            right_toggle.reset()
                        ctrl["active"] = False
                        continue

                    grip = ctrl.get("grip", 0.0)
                    if activation_mode == "toggle":
                        toggle = left_toggle if side == "left" else right_toggle
                        result = toggle.update(grip)
                        if result is not None:
                            ctrl["active"] = result
                            print(f"[pico_dual] {side} controller {'ACTIVE' if result else 'HOLD'}",
                                  flush=True)
                        else:
                            ctrl["active"] = toggle.enabled
                    else:
                        ctrl["active"] = grip >= GRIP_PRESS_THRESHOLD


                write_state(args.output, state)


                if now - last_print_time >= PRINT_INTERVAL_SECONDS:
                    left_ok = state["left"].get("tracking_valid", False)
                    right_ok = state["right"].get("tracking_valid", False)
                    left_active = state["left"].get("active", False)
                    right_active = state["right"].get("active", False)
                    print(
                        f"[pico_dual] L:{'✓' if left_ok else '✗'}"
                        f"{' ACTIVE' if left_active else ''}"
                        f"  R:{'✓' if right_ok else '✗'}"
                        f"{' ACTIVE' if right_active else ''}",
                        flush=True,
                    )
                    last_print_time = now


            if last_valid_time > 0 and (now - last_valid_time) > TRACKING_TIMEOUT_SECONDS:
                timeout_state = {
                    "left": {"tracking_valid": False, "active": False},
                    "right": {"tracking_valid": False, "active": False},
                    "head_orientation": None,
                    "head_position": None,
                    "timestamp": time.time(),
                    "pico_bridge_running": True,
                }
                write_state(args.output, timeout_state)
                left_toggle.reset()
                right_toggle.reset()
                arm_both_at = None
                last_valid_time = 0.0
                print("[pico_dual] Tracking timeout — holding position", flush=True)

    except KeyboardInterrupt:
        print("\n[pico_dual] Interrupted", flush=True)
    finally:

        shutdown_state = {
            "left": {"tracking_valid": False, "active": False},
            "right": {"tracking_valid": False, "active": False},
            "head_orientation": None,
            "head_position": None,
            "timestamp": time.time(),
            "pico_bridge_running": False,
        }
        try:
            write_state(args.output, shutdown_state)
        except Exception:
            pass
        print("[pico_dual] Shutdown complete.", flush=True)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

