#!/usr/bin/env python3


from __future__ import annotations

import json
import logging
import math
import os
import signal
import subprocess
import sys
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import yaml
import xml.etree.ElementTree as ET

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config
CONFIG = load_config()


try:
    from ghand import JointCommand, JointId, ProductType, configure_logging
    from ghand.ghand import CommType, GHand
    configure_logging(level=logging.INFO)
    HAS_GHAND_SDK = True
except ImportError:
    HAS_GHAND_SDK = False

CONTROL_FILE = CONFIG.paths.runtime.control_file
STATE_FILE = CONFIG.paths.runtime.state_file
CONFIG_FILE = CONFIG.paths.package.poses_yaml
URDF_FILE = CONFIG.paths.package.urdf


BRIDGE_BIN = PACKAGE_ROOT / "scripts" / "r1_dds_bridge"
BRIDGE_CMD_FILE = Path("/tmp/r1ghand_bridge_cmd.txt")
BRIDGE_NET_IFACE = "eno1"
BRIDGE_LD_LIB_PATH = CONFIG.paths.sdk.unitree_sdk2 / "thirdparty" / "lib" / "x86_64"


URDF_TO_DDS_IDX = {
    "left_shoulder_pitch_joint":   0,
    "left_shoulder_roll_joint":    1,
    "left_shoulder_yaw_joint":     2,
    "left_elbow_joint":            3,
    "left_wrist_roll_joint":       4,
    "right_shoulder_pitch_joint":  5,
    "right_shoulder_roll_joint":   6,
    "right_shoulder_yaw_joint":    7,
    "right_elbow_joint":           8,
    "right_wrist_roll_joint":      9,
    "head_pitch_joint":           10,
    "head_yaw_joint":             11,
}


LEFT_HAND_JOINTS = [
    "left_thumb_mcp", "left_thumb_tmc_fe", "left_thumb_tmc_aa", "left_thumb_tmc_ps",
    "left_index_pip", "left_index_mcp", "left_ff_mcp_aa",
    "left_middle_pip", "left_middle_mcp",
    "left_ring_pip", "left_ring_mcp",
    "left_little_pip", "left_little_mcp",
]

RIGHT_HAND_JOINTS = [
    "right_thumb_mcp", "right_thumb_tmc_fe", "right_thumb_tmc_aa", "right_thumb_tmc_ps",
    "right_index_pip", "right_index_mcp", "right_ff_mcp_aa",
    "right_middle_pip", "right_middle_mcp",
    "right_ring_pip", "right_ring_mcp",
    "right_little_pip", "right_little_mcp",
]

LEFT_CURL_JOINTS = [
    "left_thumb_mcp", "left_thumb_tmc_fe",
    "left_index_pip", "left_index_mcp",
    "left_middle_pip", "left_middle_mcp",
    "left_ring_pip", "left_ring_mcp",
    "left_little_pip", "left_little_mcp",
]

RIGHT_CURL_JOINTS = [
    "right_thumb_mcp", "right_thumb_tmc_fe",
    "right_index_pip", "right_index_mcp",
    "right_middle_pip", "right_middle_mcp",
    "right_ring_pip", "right_ring_mcp",
    "right_little_pip", "right_little_mcp",
]

R1_ARM_JOINTS = [
    "waist_roll_joint", "waist_yaw_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint", "left_elbow_joint", "left_wrist_roll_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_joint", "right_wrist_roll_joint",
]


HAND_HW_LIMITS_DEG: dict[str, tuple[float, float]] = {
    "thumb_mcp": (0.0, 66.0), "thumb_tmc_fe": (0.0, 50.0),
    "thumb_tmc_aa": (20.0, 90.0), "thumb_tmc_ps": (-10.0, 60.0),
    "index_pip": (0.0, 80.0), "index_mcp": (0.0, 90.0),
    "ff_mcp_aa": (-10.0, 10.0), "index_mcp_aa": (-10.0, 10.0),
    "middle_pip": (0.0, 90.0), "middle_mcp": (0.0, 90.0),
    "ring_pip": (0.0, 90.0), "ring_mcp": (0.0, 90.0),
    "little_pip": (0.0, 74.0), "little_mcp": (0.0, 90.0),
}


def load_joint_limits(urdf_path: Path) -> dict[str, tuple[float, float]]:
    if not urdf_path.exists():
        return {}
    root = ET.parse(urdf_path).getroot()
    limits = {}
    for joint in root.findall("joint"):
        name = joint.get("name")
        limit = joint.find("limit")
        if limit is None or name is None:
            continue
        limits[name] = (
            float(limit.get("lower", "-3.14159265")),
            float(limit.get("upper", "3.14159265")),
        )
    return limits


def read_ctrl() -> dict:
    try:
        if CONTROL_FILE.is_file():
            with CONTROL_FILE.open("r", encoding="utf-8") as f:
                return json.load(f)
    except Exception:
        pass
    return {}


def write_ctrl(data: dict) -> None:
    tmp = CONTROL_FILE.with_suffix(".tmp")
    with tmp.open("w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    os.replace(tmp, CONTROL_FILE)


class R1GHandControlGUI:


    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("R1 + GHand5 Left/Right Control")
        self.limits = load_joint_limits(URDF_FILE)
        self.config = yaml.safe_load(CONFIG_FILE.read_text(encoding="utf-8")) \
            if CONFIG_FILE.exists() else {}

        self.sliders: dict[str, tk.Scale] = {}
        self.slider_vars: dict[str, tk.DoubleVar] = {}
        self.targets: dict[str, float] = {}
        self._dragging: set = set()
        self._grip_updating = False
        self._programmatic = False
        self._last_grip_left = 0.0
        self._last_grip_right = 0.0
        self._slider_base: dict[str, float] = {}


        self._bridge_proc: subprocess.Popen | None = None
        self._sync_enabled = tk.BooleanVar(value=False)
        self._bridge_ready = False


        self.sim_vel_arm = 0.10
        self.sim_vel_hand = 0.08

        self._build_ui()
        self._sync_from_sim()
        self._poll_sim_feedback()


        self.root.protocol("WM_DELETE_WINDOW", self._on_close)


    def _start_bridge(self) -> None:

        if self._bridge_proc is not None:
            return
        if not BRIDGE_BIN.is_file():
            print(f"[bridge] ERROR: binary not found: {BRIDGE_BIN}")
            self._sync_enabled.set(False)
            return


        self._write_bridge_cmd(active=False)

        env = os.environ.copy()
        env["LD_LIBRARY_PATH"] = f"{BRIDGE_LD_LIB_PATH}:{env.get('LD_LIBRARY_PATH', '')}"
        try:
            self._bridge_proc = subprocess.Popen(
                [str(BRIDGE_BIN), BRIDGE_NET_IFACE],
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
            )
            print(f"[bridge] started (PID={self._bridge_proc.pid})")
            self.root.after(500, self._drain_bridge_stdout)
        except Exception as e:
            print(f"[bridge] failed to start: {e}")
            self._bridge_proc = None
            self._sync_enabled.set(False)

    def _stop_bridge(self) -> None:

        if self._bridge_proc is None:
            return

        self._write_bridge_cmd(active=False)
        time.sleep(0.15)
        try:
            self._bridge_proc.send_signal(signal.SIGINT)
            self._bridge_proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self._bridge_proc.kill()
            self._bridge_proc.wait(timeout=1)
        except Exception:
            pass
        print("[bridge] stopped")
        self._bridge_proc = None
        self._bridge_ready = False

    def _drain_bridge_stdout(self) -> None:

        if self._bridge_proc is None or self._bridge_proc.poll() is not None:
            if self._bridge_proc and self._bridge_proc.poll() is not None:
                print(f"[bridge] exited (code={self._bridge_proc.returncode})")
                self._bridge_proc = None
                self._bridge_ready = False
            return
        try:
            line = None
            if self._bridge_proc.stdout:
                import select
                if select.select([self._bridge_proc.stdout], [], [], 0)[0]:
                    line = self._bridge_proc.stdout.readline()
        except Exception:
            line = None
        if line:
            line = line.rstrip()
            print(f"[bridge] {line}")
            if "heartbeat" in line:
                self._bridge_ready = True
        self.root.after(500, self._drain_bridge_stdout)

    def _write_bridge_cmd(self, active: bool = True,
                          targets: dict[str, float] | None = None) -> None:

        lines = [f"active={'1' if active else '0'}"]
        if targets:
            for name, rad in targets.items():
                if name in URDF_TO_DDS_IDX:
                    lines.append(f"{name}={rad:.6f}")
        try:
            tmp = BRIDGE_CMD_FILE.with_suffix(".tmp")
            tmp.write_text("\n".join(lines) + "\n", encoding="utf-8")
            os.replace(tmp, BRIDGE_CMD_FILE)
        except Exception as e:
            print(f"[bridge] write error: {e}")

    def _toggle_sync(self) -> None:

        if self._sync_enabled.get():
            self._start_bridge()

            current_targets = {n: self.slider_vars[n].get()
                               for n in URDF_TO_DDS_IDX if n in self.slider_vars}
            self._write_bridge_cmd(active=True, targets=current_targets)
            self._sync_status_var.set("● SYNC ON  (drag slider to move robot)")
        else:
            self._stop_bridge()
            self._sync_status_var.set("○ sync off")

    def _on_close(self) -> None:

        self._stop_bridge()
        self.root.destroy()


    def _publish_sim_targets(self):
        ctrl = read_ctrl()
        dof_map = ctrl.get("dof_name_map", {})
        jt = {}
        for name, rad in self.targets.items():
            if name in dof_map:
                jt[str(dof_map[name])] = rad
        ctrl["joint_targets_by_index"] = jt
        ctrl["ros2_vel_limit_arm"] = self.sim_vel_arm
        ctrl["ros2_vel_limit_hand"] = self.sim_vel_hand
        ctrl["mode"] = "manual"
        write_ctrl(ctrl)


    def _on_slider(self, name: str):
        if self._programmatic or self._grip_updating:
            return
        val = self.slider_vars[name].get()
        self.targets[name] = val
        self._slider_base[name] = val
        self._programmatic = True
        self.grip_left_var.set(0.0)
        self.grip_left_label_var.set("L:0%")
        self.grip_right_var.set(0.0)
        self.grip_right_label_var.set("R:0%")
        self._programmatic = False
        self._publish_sim_targets()


        if self._sync_enabled.get() and name in URDF_TO_DDS_IDX:
            self._write_bridge_cmd(active=True, targets={name: val})

    def _on_grip_change(self, side: str, value: str):
        if self._programmatic:
            return
        grip = float(value)
        if side == "left":
            self.grip_left_label_var.set(f"L:{int(grip * 100)}%")
            if abs(self._last_grip_left) < 1e-6 and grip > 1e-6:
                self._anchor_grip_base(LEFT_CURL_JOINTS)
            self._last_grip_left = grip
            self._apply_grip(grip, LEFT_CURL_JOINTS)
        else:
            self.grip_right_label_var.set(f"R:{int(grip * 100)}%")
            if abs(self._last_grip_right) < 1e-6 and grip > 1e-6:
                self._anchor_grip_base(RIGHT_CURL_JOINTS)
            self._last_grip_right = grip
            self._apply_grip(grip, RIGHT_CURL_JOINTS)
        self._publish_sim_targets()

    def _anchor_grip_base(self, joint_list):
        for name in joint_list:
            if name in self.slider_vars:
                self._slider_base[name] = self.slider_vars[name].get()

    def _apply_grip(self, grip: float, joint_list):
        self._grip_updating = True
        try:
            for name in joint_list:
                if name not in self.slider_vars:
                    continue
                base_name = name.split("left_", 1)[-1] if "left_" in name else \
                            name.split("right_", 1)[-1]
                hw = HAND_HW_LIMITS_DEG.get(base_name)
                if hw:
                    lo, hi = math.radians(hw[0]), math.radians(hw[1])
                else:
                    lo, hi = self.limits.get(name, (0.0, 1.5708))
                base = self._slider_base.get(name, 0.0)
                tightened = max(lo, min(hi, base + (hi - base) * grip))
                self._programmatic = True
                self.slider_vars[name].set(tightened)
                self._programmatic = False
                self.targets[name] = tightened
        finally:
            self._grip_updating = False


    def _apply_preset(self, arm_preset: str | None,
                      left_hand_preset: str | None,
                      right_hand_preset: str | None):
        self._programmatic = True
        try:
            ctrl = read_ctrl()
            if arm_preset:
                ctrl["arm_preset"] = arm_preset
                for name, val in self.config.get("arm_poses", {}).get(arm_preset, {}).items():
                    if name in self.slider_vars:
                        self.slider_vars[name].set(val)
                        self.targets[name] = val
                        self._slider_base[name] = val
            hand_poses = self.config.get("hand_poses", {})
            if left_hand_preset and left_hand_preset in hand_poses:
                for full_name, val in hand_poses[left_hand_preset].items():
                    if not full_name.startswith("left_"):
                        continue
                    if full_name in self.slider_vars:
                        self.slider_vars[full_name].set(val)
                        self.targets[full_name] = val
                        self._slider_base[full_name] = val
            if right_hand_preset and right_hand_preset in hand_poses:
                for full_name, val in hand_poses[right_hand_preset].items():
                    if not full_name.startswith("right_"):
                        continue
                    if full_name in self.slider_vars:
                        self.slider_vars[full_name].set(val)
                        self.targets[full_name] = val
                        self._slider_base[full_name] = val
            write_ctrl(ctrl)
            self.grip_left_var.set(0.0)
            self.grip_right_var.set(0.0)
        finally:
            self._programmatic = False
        self._publish_sim_targets()


    def _sync_from_sim(self):
        print("[INFO] Waiting for simulation state file...")
        deadline = time.time() + 12.0
        while time.time() < deadline:
            try:
                if not STATE_FILE.is_file():
                    time.sleep(0.5)
                    continue
                state = json.loads(STATE_FILE.read_text())
                phys = state.get("joint_positions_by_index", {})
                if not phys:
                    time.sleep(0.5)
                    continue
                ctrl = read_ctrl()
                dof_map = ctrl.get("dof_name_map", {})
                if not dof_map:
                    time.sleep(0.5)
                    continue
                self._programmatic = True
                try:
                    for name, idx in dof_map.items():
                        if name in self.slider_vars:
                            val = float(phys.get(str(idx), 0.0))
                            self.slider_vars[name].set(val)
                            self.targets[name] = val
                            self._slider_base[name] = val
                finally:
                    self._programmatic = False
                print(f"[INFO] Synced {len(dof_map)} joints from simulation")
                return
            except Exception:
                time.sleep(0.5)
        print("[WARN] Timeout waiting for simulation")

    def _poll_sim_feedback(self):
        try:
            ctrl = read_ctrl()
            self.phase_var.set(ctrl.get("sim_phase", "unknown"))
        except Exception:
            pass
        self.root.after(200, self._poll_sim_feedback)


    def _build_ui(self):
        pad = {"padx": 6, "pady": 4}


        top = ttk.Frame(self.root)
        top.pack(fill=tk.X, **pad)
        ttk.Label(top, text="Phase:").pack(side=tk.LEFT)
        self.phase_var = tk.StringVar(value="waiting...")
        ttk.Label(top, textvariable=self.phase_var).pack(side=tk.LEFT, padx=6)


        self._sync_status_var = tk.StringVar(value="○ sync off")
        sync_cb = ttk.Checkbutton(top, text="Sync Real Robot",
                                  variable=self._sync_enabled,
                                  command=self._toggle_sync)
        sync_cb.pack(side=tk.LEFT, padx=12)
        ttk.Label(top, textvariable=self._sync_status_var,
                  foreground="red").pack(side=tk.LEFT)

        ttk.Label(top, text="R1 Upper Body + GHand5 L/R",
                  font=("", 12, "bold"), foreground="blue").pack(side=tk.RIGHT, padx=10)


        pf = ttk.LabelFrame(self.root, text="Quick Presets")
        pf.pack(fill=tk.X, **pad)
        ttk.Button(pf, text="Home Pose",
                   command=lambda: self._apply_preset("home", "open", "open")
                   ).pack(side=tk.LEFT, **pad)
        ttk.Button(pf, text="Left Hand Open",
                   command=lambda: self._apply_preset(None, "open", None)
                   ).pack(side=tk.LEFT, **pad)
        ttk.Button(pf, text="Left Hand Grasp",
                   command=lambda: self._apply_preset(None, "grasp", None)
                   ).pack(side=tk.LEFT, **pad)
        ttk.Button(pf, text="Right Hand Open",
                   command=lambda: self._apply_preset(None, None, "open")
                   ).pack(side=tk.LEFT, **pad)
        ttk.Button(pf, text="Right Hand Grasp",
                   command=lambda: self._apply_preset(None, None, "grasp")
                   ).pack(side=tk.LEFT, **pad)
        ttk.Button(pf, text="Both Open",
                   command=lambda: self._apply_preset(None, "open", "open")
                   ).pack(side=tk.LEFT, **pad)
        ttk.Button(pf, text="Both Grasp",
                   command=lambda: self._apply_preset(None, "grasp", "grasp")
                   ).pack(side=tk.LEFT, **pad)


        sf = ttk.LabelFrame(self.root, text="Sim Velocity Limit (rad/step)")
        sf.pack(fill=tk.X, **pad)
        arm_row = ttk.Frame(sf)
        arm_row.pack(fill=tk.X, padx=4, pady=2)
        self.sim_vel_arm_label = tk.StringVar(value="Arm: 0.100")
        ttk.Label(arm_row, text="Arm:", width=8).pack(side=tk.LEFT)
        tk.Scale(arm_row, from_=0.01, to=1.0, resolution=0.01,
                 orient=tk.HORIZONTAL, length=250, showvalue=False,
                 command=self._on_sim_vel_arm).pack(side=tk.LEFT, padx=4)
        arm_row.winfo_children()[1].set(0.10)
        ttk.Label(arm_row, textvariable=self.sim_vel_arm_label, width=20).pack(side=tk.LEFT)

        hand_row = ttk.Frame(sf)
        hand_row.pack(fill=tk.X, padx=4, pady=2)
        self.sim_vel_hand_label = tk.StringVar(value="Hand: 0.080")
        ttk.Label(hand_row, text="Hand:", width=8).pack(side=tk.LEFT)
        tk.Scale(hand_row, from_=0.01, to=1.0, resolution=0.01,
                 orient=tk.HORIZONTAL, length=250, showvalue=False,
                 command=self._on_sim_vel_hand).pack(side=tk.LEFT, padx=4)
        hand_row.winfo_children()[1].set(0.08)
        ttk.Label(hand_row, textvariable=self.sim_vel_hand_label, width=20).pack(side=tk.LEFT)


        grip_frame = ttk.LabelFrame(self.root, text="Grip Tightness")
        grip_frame.pack(fill=tk.X, **pad)


        left_grip_row = ttk.Frame(grip_frame)
        left_grip_row.pack(fill=tk.X, padx=4, pady=2)
        ttk.Label(left_grip_row, text="Left:", width=8).pack(side=tk.LEFT)
        self.grip_left_var = tk.DoubleVar(value=0.0)
        self.grip_left_label_var = tk.StringVar(value="L:0%")
        tk.Scale(left_grip_row, from_=0.0, to=1.0, resolution=0.02,
                 orient=tk.HORIZONTAL, length=300, showvalue=False,
                 variable=self.grip_left_var,
                 command=lambda v: self._on_grip_change("left", v)
                 ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=4)
        ttk.Label(left_grip_row, textvariable=self.grip_left_label_var, width=6).pack(side=tk.LEFT)


        right_grip_row = ttk.Frame(grip_frame)
        right_grip_row.pack(fill=tk.X, padx=4, pady=2)
        ttk.Label(right_grip_row, text="Right:", width=8).pack(side=tk.LEFT)
        self.grip_right_var = tk.DoubleVar(value=0.0)
        self.grip_right_label_var = tk.StringVar(value="R:0%")
        tk.Scale(right_grip_row, from_=0.0, to=1.0, resolution=0.02,
                 orient=tk.HORIZONTAL, length=300, showvalue=False,
                 variable=self.grip_right_var,
                 command=lambda v: self._on_grip_change("right", v)
                 ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=4)
        ttk.Label(right_grip_row, textvariable=self.grip_right_label_var, width=6).pack(side=tk.LEFT)


        nb = ttk.Notebook(self.root)
        nb.pack(fill=tk.BOTH, expand=True, **pad)
        self.arm_tab = ttk.Frame(nb)
        self.left_hand_tab = ttk.Frame(nb)
        self.right_hand_tab = ttk.Frame(nb)
        nb.add(self.arm_tab, text="R1 Arm (12 DOF)")
        nb.add(self.left_hand_tab, text="Left Hand (13 DOF)")
        nb.add(self.right_hand_tab, text="Right Hand (13 DOF)")
        self._build_sliders(self.arm_tab, R1_ARM_JOINTS)
        self._build_sliders(self.left_hand_tab, LEFT_HAND_JOINTS)
        self._build_sliders(self.right_hand_tab, RIGHT_HAND_JOINTS)


        hint = ttk.LabelFrame(self.root, text="Info")
        hint.pack(fill=tk.X, **pad)
        ttk.Label(hint, justify=tk.LEFT, foreground="gray", text=(
            "R1 upper body (waist + L/R arms) + GHand5 left + right dexterous hands.\n"
            "Sliders control simulation. Grip slider biases curl joints from current position.\n"
            "☑ Sync Real Robot: drag a slider → moves ONLY that joint on the real R1.\n"
            "   (Presets are NOT sent to real robot. Robot starts from its current pose.)\n"
            f"Simulation reads from: {CONTROL_FILE}"
        )).pack(padx=6, pady=4)

    def _build_sliders(self, parent: ttk.Frame, names: list[str]):
        for name in names:
            base_name = name.split("left_", 1)[-1] if "left_" in name else \
                        name.split("right_", 1)[-1]
            hw = HAND_HW_LIMITS_DEG.get(base_name)
            if hw:
                lo, hi = math.radians(hw[0]), math.radians(hw[1])
            else:
                lo, hi = self.limits.get(name, (-3.14, 3.14))
            f = ttk.Frame(parent)
            f.pack(fill=tk.X, padx=4, pady=2)
            ttk.Label(f, text=name, width=28).pack(side=tk.LEFT)
            var = tk.DoubleVar(value=0.0)
            scale = tk.Scale(f, from_=lo, to=hi, resolution=0.001,
                             orient=tk.HORIZONTAL, length=280, variable=var,
                             command=lambda _v, n=name: self._on_slider(n))
            scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
            scale.bind("<ButtonPress-1>",
                       lambda _e, n=name: self._dragging.add(n))
            scale.bind("<ButtonRelease-1>",
                       lambda _e, n=name: self._dragging.discard(n))
            self.sliders[name] = scale
            self.slider_vars[name] = var
            self._slider_base[name] = 0.0


    def _on_sim_vel_arm(self, value: str):
        self.sim_vel_arm = round(float(value), 3)
        self.sim_vel_arm_label.set(f"Arm: {self.sim_vel_arm:.3f}")
        self._publish_sim_targets()

    def _on_sim_vel_hand(self, value: str):
        self.sim_vel_hand = round(float(value), 3)
        self.sim_vel_hand_label.set(f"Hand: {self.sim_vel_hand:.3f}")
        self._publish_sim_targets()


def main():
    root = tk.Tk()
    app = R1GHandControlGUI(root)
    root.protocol("WM_DELETE_WINDOW", root.destroy)
    root.mainloop()


if __name__ == "__main__":
    main()

