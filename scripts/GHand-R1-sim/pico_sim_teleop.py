#!/usr/bin/env python3


from __future__ import annotations

import json
import os
import sys
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import numpy as np


SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config
CONFIG = load_config()

PICO_STATE_FILE = CONFIG.paths.pico.state_file
SIM_CONTROL_FILE = CONFIG.paths.runtime.control_file
SIM_STATE_FILE = CONFIG.paths.runtime.state_file


try:
    from src.retargeting.arm_ik_official import PicoR1DualArmIK
    _HAS_IK = True
except ImportError:
    _HAS_IK = False
    print("[ERROR] src.retargeting.arm_ik_official module not found. "
          "Run: source /opt/ros/humble/setup.bash")
    sys.exit(1)


_ARM10_JOINT_NAMES = list(CONFIG.assets.arm10_joints)


_HAND_JOINT_NAMES = (
    list(CONFIG.assets.hand_left_joints) + list(CONFIG.assets.hand_right_joints)
)

RECORDINGS_DIR = CONFIG.paths.package.recordings_sim


def _read_json(path: Path) -> dict:

    try:
        if path.is_file():
            with path.open("r", encoding="utf-8") as f:
                return json.load(f)
    except Exception:
        pass
    return {}


def _write_json(path: Path, data: dict) -> None:

    tmp = path.with_suffix(".tmp")
    try:
        with tmp.open("w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False)
        os.replace(tmp, path)
    except Exception as e:
        print(f"[WARN] write_json({path}): {e}")


def _request_pico_hold_both() -> None:

    try:
        Path("/tmp/r1_pico_cmd.json").write_text(
            json.dumps({"action": "hold_both"}), encoding="utf-8")
    except Exception:
        pass


class PicoSimTeleop:


    def __init__(self):
        if not _HAS_IK:
            raise RuntimeError("PicoR1DualArmIK not available")


        self._enabled = False
        self._stopping = False
        self._paused = False
        self._waist_at_stop: float = 0.0
        self._lp_trigger_held = False
        self._lp_trigger_since: float | None = None
        self._lp_trigger_fired = False
        self._lp_trigger_hold_sec = 1.0


        self._recording = False
        self._rec_file: Path | None = None
        self._rec_fh = None
        self._rec_frames = 0
        self._playing = False
        self._play_frames: list[list[float]] = []
        self._play_hand_frames: list[list[float] | None] = []
        self._play_waist: list[float] = []
        self._play_index = 0
        self._play_speed = 1.0
        self._play_file: str | None = None

        self._ik: PicoR1DualArmIK | None = None
        self._timer_id: str | None = None
        self._dof_name_map: dict[str, int] = {}
        self._last_dof_map_read = 0.0
        self._frame_count = 0
        self._last_pico_ts = 0.0
        self._original_q: list[float] | None = None
        self._first_enable = True


        self._waist_yaw: float = 0.0
        self._original_waist_yaw: float = 0.0
        self._waist_yaw_max_rate: float = 1.0
        self._waist_yaw_limit: float = CONFIG.ik.waist_yaw_limit


        self.root = tk.Tk()
        self.root.title("Pico → Sim Teleop")
        self.root.geometry("800x800")
        self.root.resizable(True, True)
        self.root.minsize(650, 700)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)


        canvas = tk.Canvas(self.root, highlightthickness=0)
        scrollbar = ttk.Scrollbar(self.root, orient=tk.VERTICAL, command=canvas.yview)
        self._main_frame = ttk.Frame(canvas, padding=12)
        self._main_frame.bind("<Configure>", lambda e: canvas.configure(
            scrollregion=canvas.bbox("all")))
        canvas.create_window((0, 0), window=self._main_frame, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        canvas.bind("<MouseWheel>", lambda e: canvas.yview_scroll(-1 * (e.delta // 120), "units"))

        frame = self._main_frame


        ttk.Label(frame, text="Pico → Isaac Lab Sim Teleop",
                  font=("", 13, "bold")).pack(anchor=tk.W, pady=(0, 8))


        row1 = ttk.Frame(frame)
        row1.pack(fill=tk.X, pady=2)
        ttk.Label(row1, text="Sim 状态:", width=10).pack(side=tk.LEFT)
        self.sim_status_var = tk.StringVar(value="检测中...")
        ttk.Label(row1, textvariable=self.sim_status_var,
                  foreground="gray").pack(side=tk.LEFT)


        row2 = ttk.Frame(frame)
        row2.pack(fill=tk.X, pady=2)
        ttk.Label(row2, text="Pico 状态:", width=10).pack(side=tk.LEFT)
        self.pico_status_var = tk.StringVar(value="---")
        ttk.Label(row2, textvariable=self.pico_status_var).pack(side=tk.LEFT)

        row2b = ttk.Frame(frame)
        row2b.pack(fill=tk.X, pady=1)
        ttk.Label(row2b, text="", width=10).pack(side=tk.LEFT)
        self.pico_detail_var = tk.StringVar(value="L:---  R:---")
        ttk.Label(row2b, textvariable=self.pico_detail_var,
                  foreground="gray").pack(side=tk.LEFT)


        row2c = ttk.Frame(frame)
        row2c.pack(fill=tk.X, pady=1)
        ttk.Label(row2c, text="", width=10).pack(side=tk.LEFT)
        self.waist_var = tk.StringVar(value="腰部: 0.00 rad")
        ttk.Label(row2c, textvariable=self.waist_var,
                  foreground="#335").pack(side=tk.LEFT)
        ttk.Label(row2c, text="  (A键← B键→)", foreground="gray",
                  font=("", 9)).pack(side=tk.LEFT)


        row3 = ttk.Frame(frame)
        row3.pack(fill=tk.X, pady=2)
        ttk.Label(row3, text="IK 状态:", width=10).pack(side=tk.LEFT)
        self.ik_status_var = tk.StringVar(value="未初始化")
        ttk.Label(row3, textvariable=self.ik_status_var,
                  foreground="gray").pack(side=tk.LEFT)


        row4 = ttk.Frame(frame)
        row4.pack(fill=tk.X, pady=(10, 4))
        self._btn_start = ttk.Button(row4, text="▶ 启用遥操",
                                     command=self._start_teleop)
        self._btn_start.pack(side=tk.LEFT, padx=(0, 6))
        self._btn_stop = ttk.Button(row4, text="■ 停止遥操 (回原点)",
                                    command=self._stop_teleop, state=tk.DISABLED)
        self._btn_stop.pack(side=tk.LEFT, padx=(0, 6))
        self._btn_pause = ttk.Button(row4, text="⏸ 暂停 (保持当前)",
                                     command=self._pause_teleop, state=tk.DISABLED)
        self._btn_pause.pack(side=tk.LEFT, padx=(0, 6))
        self._btn_restart = ttk.Button(row4, text="↻ 重启遥操",
                                       command=self._restart_teleop, state=tk.DISABLED)
        self._btn_restart.pack(side=tk.LEFT)


        row5 = ttk.Frame(frame)
        row5.pack(fill=tk.X, pady=2)
        ttk.Label(row5, text="灵敏度:", width=10).pack(side=tk.LEFT)
        self.sens_var = tk.DoubleVar(value=1.0)
        sens_scale = ttk.Scale(row5, from_=0.1, to=2.0, variable=self.sens_var,
                               orient=tk.HORIZONTAL, length=180,
                               command=self._on_sensitivity)
        sens_scale.pack(side=tk.LEFT, padx=4)
        self.sens_label_var = tk.StringVar(value="1.0x")
        ttk.Label(row5, textvariable=self.sens_label_var, width=5).pack(side=tk.LEFT)


        self._slider_scale_vars: list[tk.DoubleVar] = []
        self._slider_value_labels: list[tk.StringVar] = []
        self._slider_programmatic = False

        jl_frame = ttk.LabelFrame(frame, text="关节控制 (Joint Control)", padding=4)
        jl_frame.pack(fill=tk.X, pady=(8, 2))


        jl_toolbar = ttk.Frame(jl_frame)
        jl_toolbar.pack(fill=tk.X, pady=(0, 4))
        ttk.Button(jl_toolbar, text="📥 读取当前角度", command=self._sync_sliders_from_sim).pack(side=tk.LEFT, padx=2)
        ttk.Button(jl_toolbar, text="↺ 全部归零", command=self._zero_all_sliders).pack(side=tk.LEFT, padx=2)
        self._slider_status_var = tk.StringVar(value="")
        ttk.Label(jl_toolbar, textvariable=self._slider_status_var,
                  foreground="gray", font=("", 9)).pack(side=tk.LEFT, padx=8)


        _LIMITS = [
            (CONFIG.ik.arm_lower[i], CONFIG.ik.arm_upper[i]) for i in range(10)
        ]
        _DISPLAY_NAMES = [
            "L_肩俯仰", "L_肩侧翻", "L_肩偏航", "L_肘", "L_腕滚",
            "R_肩俯仰", "R_肩侧翻", "R_肩偏航", "R_肘", "R_腕滚",
        ]


        jl_grid = ttk.Frame(jl_frame)
        jl_grid.pack(fill=tk.X)

        for col_side, col_name, indices in [
            (0, "◀ 左臂 Left Arm", range(5)),
            (1, "右臂 Right Arm ▶", range(5, 10)),
        ]:
            col_frame = ttk.Frame(jl_grid)
            col_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=4)

            ttk.Label(col_frame, text=col_name, font=("", 10, "bold")).pack(anchor=tk.W, pady=(0, 2))

            for idx in indices:
                lo, hi = _LIMITS[idx]
                name = _DISPLAY_NAMES[idx]
                row = ttk.Frame(col_frame)
                row.pack(fill=tk.X, pady=1)

                ttk.Label(row, text=name, width=8, font=("monospace", 9)).pack(side=tk.LEFT)

                var = tk.DoubleVar(value=0.0)
                self._slider_scale_vars.append(var)
                lbl_var = tk.StringVar(value=" 0.000")
                self._slider_value_labels.append(lbl_var)

                scale = ttk.Scale(row, from_=lo, to=hi, variable=var,
                                  orient=tk.HORIZONTAL, length=140,
                                  command=lambda v, i=idx: self._on_slider_change(i, float(v)))
                scale.pack(side=tk.LEFT, padx=2)

                val_label = ttk.Label(row, textvariable=lbl_var, width=8,
                                      font=("monospace", 9), foreground="#555")
                val_label.pack(side=tk.LEFT, padx=2)


        row6 = ttk.Frame(frame)
        row6.pack(fill=tk.X, pady=2)
        ttk.Label(row6, text="帧数:", width=10).pack(side=tk.LEFT)
        self.frame_var = tk.StringVar(value="0")
        ttk.Label(row6, textvariable=self.frame_var,
                  foreground="gray").pack(side=tk.LEFT)


        row7 = ttk.Frame(frame)
        row7.pack(fill=tk.X, pady=(8, 2))
        self.rec_btn = ttk.Button(row7, text="● 录制", command=self._toggle_recording)
        self.rec_btn.pack(side=tk.LEFT, padx=2)
        self.rec_status_var = tk.StringVar(value="")
        ttk.Label(row7, textvariable=self.rec_status_var,
                  foreground="gray", font=("", 9)).pack(side=tk.LEFT, padx=4)

        row7b = ttk.Frame(frame)
        row7b.pack(fill=tk.X, pady=2)
        self.play_btn = ttk.Button(row7b, text="▶ 回放", command=self._start_playback,
                                   state=tk.DISABLED)
        self.play_btn.pack(side=tk.LEFT, padx=2)
        self.play_stop_btn = ttk.Button(row7b, text="■ 停止回放",
                                        command=self._stop_playback, state=tk.DISABLED)
        self.play_stop_btn.pack(side=tk.LEFT, padx=2)
        ttk.Button(row7b, text="📂 选择…", command=self._browse_recording).pack(side=tk.LEFT, padx=2)
        ttk.Label(row7b, text="倍速:").pack(side=tk.LEFT, padx=(8, 2))
        self.play_speed_var = tk.DoubleVar(value=1.0)


        tk.Spinbox(row7b, from_=0.2, to=4.0, increment=0.1,
                   textvariable=self.play_speed_var, width=5).pack(side=tk.LEFT)
        self.play_status_var = tk.StringVar(value="")
        ttk.Label(row7b, textvariable=self.play_status_var,
                  foreground="gray", font=("", 9)).pack(side=tk.LEFT, padx=6)


        btn_row = ttk.Frame(frame)
        btn_row.pack(fill=tk.X, pady=(12, 0))
        ttk.Button(btn_row, text="退出", command=self._on_close).pack(side=tk.RIGHT)


        log_frame = ttk.LabelFrame(frame, text="日志", padding=4)
        log_frame.pack(fill=tk.BOTH, expand=True, pady=(8, 0))
        self.log_text = tk.Text(log_frame, height=5, width=48, state=tk.DISABLED,
                                font=("monospace", 9), wrap=tk.WORD)
        scrollbar = ttk.Scrollbar(log_frame, orient=tk.VERTICAL,
                                  command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scrollbar.set)
        self.log_text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)


        self._check_sim()
        self._gesture_tick()
        self._log("Pico Sim Teleop 已启动")
        self._log("请先启动仿真: run_r1ghand.py --mode gui --viz kit")
        self._log("并确保 Pico 桥已运行: scripts/run_pico_dual_bridge.sh")


    def _log(self, msg: str):

        ts = time.strftime("%H:%M:%S")
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, f"[{ts}] {msg}\n")
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)
        print(f"[PicoSim] {msg}")


    def _check_sim(self):

        ctrl = _read_json(SIM_CONTROL_FILE)
        state = _read_json(SIM_STATE_FILE)

        sim_running = bool(ctrl.get("sim_phase") == "running" or state.get("joint_names"))
        if sim_running:
            self.sim_status_var.set("● 运行中")

            if time.time() - self._last_dof_map_read > 2.0:
                dof_map = ctrl.get("dof_name_map", {})
                if dof_map:
                    self._dof_name_map = dof_map
                    self._last_dof_map_read = time.time()

                    missing = [n for n in _ARM10_JOINT_NAMES if n not in dof_map]
                    if missing:
                        self.sim_status_var.set(f"⚠ DOF映射缺失{len(missing)}个关节")
                    else:
                        self.sim_status_var.set("● 运行中 (10/10臂关节)")
        else:
            self.sim_status_var.set("○ 未检测到仿真")


            if self._enabled:
                self._log("仿真断开，自动停止遥操")
                self._stop_teleop()

        self.root.after(1000, self._check_sim)


    def _start_teleop(self):

        if self._enabled or self._stopping:
            return


        if self._ik is None:
            self.ik_status_var.set("初始化中...")
            self.root.update()
            try:
                self._ik = PicoR1DualArmIK()
                self.ik_status_var.set("就绪 ✓")
                self._log("IK 求解器已初始化 (CasADi+IPOPT)")
            except Exception as e:
                self.ik_status_var.set(f"错误: {e}")
                self._log(f"IK 初始化失败: {e}")
                return


        if not self._paused:
            current_q = self._read_sim_arm_joints()

            self._waist_yaw = self._read_sim_waist_yaw()
            self._original_waist_yaw = self._waist_yaw

            if any(abs(v) > 0.001 for v in current_q):
                self._original_q = list(current_q)
                self._log(f"已记录原点: L={[round(v,2) for v in current_q[:5]]} "
                          f"R={[round(v,2) for v in current_q[5:]]} waist={self._waist_yaw:.2f}")
            else:
                self._original_q = None
                self._log("⚠ 未检测到有效关节角，停止时将回到零位")

        self._enabled = True
        self._stopping = False
        self._paused = False
        self._first_enable = False
        self._frame_count = 0
        self._btn_start.configure(state=tk.DISABLED)
        self._btn_stop.configure(state=tk.NORMAL)
        self._btn_pause.configure(state=tk.NORMAL)
        self._btn_restart.configure(state=tk.DISABLED)
        self.pico_status_var.set("遥操中 ●")
        self._log("遥操已启用 — 握把键激活手柄后移动")
        self._teleop_tick()

    def _stop_teleop(self):

        if self._stopping or (not self._enabled and not self._paused):
            return

        self._stopping = True
        self._paused = False
        self._waist_at_stop = self._waist_yaw
        self._btn_start.configure(state=tk.DISABLED)
        self._btn_stop.configure(state=tk.DISABLED)
        self._btn_pause.configure(state=tk.DISABLED)
        self._btn_restart.configure(state=tk.DISABLED)


        if self._ik is not None:
            self._ik._deactivate("left")
            self._ik._deactivate("right")


        _request_pico_hold_both()

        target_q = self._original_q if self._original_q is not None else [0.0] * 10
        self.ik_status_var.set("回原点中...")
        self._log(f"正在回到原点: "
                  f"L={[round(v,2) for v in target_q[:5]]} "
                  f"R={[round(v,2) for v in target_q[5:]]}")
        self._return_tick(target_q, start_q=self._read_sim_arm_joints(), steps=0)

    def _pause_teleop(self):

        if not self._enabled or self._stopping:
            return

        self._enabled = False
        self._stopping = False
        self._paused = True


        if self._ik is not None:
            self._ik._deactivate("left")
            self._ik._deactivate("right")


        _request_pico_hold_both()

        self._btn_start.configure(state=tk.NORMAL)
        self._btn_stop.configure(state=tk.NORMAL)
        self._btn_pause.configure(state=tk.DISABLED)
        self._btn_restart.configure(state=tk.NORMAL)
        self.pico_status_var.set("已暂停 ⏸")
        self.ik_status_var.set("已暂停 (保持当前关节)")
        self._log("遥操已暂停 — 保持当前关节")

    def _restart_teleop(self):

        if self._enabled:
            return
        self._log("重启遥操...")
        self._start_teleop()

    def _handle_long_press(self, pico_state) -> bool:

        trig = pico_state.get("right", {}).get("trigger", 0.0)
        pressed = trig > 0.5
        now = time.time()

        if pressed and not self._lp_trigger_held:
            self._lp_trigger_held = True
            self._lp_trigger_since = now
            self._lp_trigger_fired = False
        elif pressed and self._lp_trigger_held and not self._lp_trigger_fired:
            if now - self._lp_trigger_since >= self._lp_trigger_hold_sec:
                self._lp_trigger_fired = True
                if self._enabled:
                    self._log("长按扳机 → 暂停")
                    self._pause_teleop()
                elif self._paused:
                    self._log("长按扳机 → 恢复")
                    self._start_teleop()
                return True
        elif not pressed and self._lp_trigger_held:
            self._lp_trigger_held = False
            self._lp_trigger_since = None
            self._lp_trigger_fired = False
        return False

    def _gesture_tick(self):

        pico_state = self._read_pico_state()
        if pico_state is not None:
            self._handle_long_press(pico_state)
        self.root.after(100, self._gesture_tick)


    def _return_tick(self, target_q: list[float], start_q: list[float], steps: int):

        max_steps = 60
        if steps >= max_steps:

            self._waist_yaw = self._original_waist_yaw
            self.waist_var.set(f"腰部: {self._waist_yaw:+.2f} rad")
            self._write_return_targets(target_q)
            self._enabled = False
            self._stopping = False
            self._paused = False
            self._ik = None
            self.ik_status_var.set("已回原点 ✓")
            self.pico_status_var.set("已停止")
            self._btn_start.configure(state=tk.NORMAL)
            self._btn_stop.configure(state=tk.DISABLED)
            self._btn_pause.configure(state=tk.DISABLED)
            self._btn_restart.configure(state=tk.NORMAL)
            self._log("已回到原点，遥操已停止")
            return


        t = (steps + 1) / max_steps
        alpha = t * t * (3 - 2 * t)
        current = [start_q[i] + (target_q[i] - start_q[i]) * alpha
                   for i in range(10)]

        self._waist_yaw = self._waist_at_stop + (self._original_waist_yaw - self._waist_at_stop) * alpha
        self._write_return_targets(current)

        self.ik_status_var.set(f"回原点中... {int(alpha*100)}%")
        self.root.after(33, lambda: self._return_tick(target_q, start_q, steps + 1))

    def _write_return_targets(self, q: list[float]):

        ctrl = _read_json(SIM_CONTROL_FILE)
        dof_map = ctrl.get("dof_name_map", self._dof_name_map)
        if dof_map:
            self._dof_name_map = dof_map

        jt = ctrl.get("joint_targets_by_index", {})
        for i, name in enumerate(_ARM10_JOINT_NAMES):
            sim_idx = dof_map.get(name)
            if sim_idx is not None:
                jt[str(sim_idx)] = float(q[i])


        waist_idx = dof_map.get("waist_yaw_joint")
        if waist_idx is not None:
            jt[str(waist_idx)] = self._waist_yaw

        ctrl["joint_targets_by_index"] = jt
        ctrl["mode"] = "manual"
        _write_json(SIM_CONTROL_FILE, ctrl)


    def _teleop_tick(self):

        if not self._enabled or self._stopping:
            return

        try:

            current_q = self._read_sim_arm_joints()


            pico_state = self._read_pico_state()
            if pico_state is None:

                self._reschedule()
                return


            self._update_pico_display(pico_state)


            a_btn = pico_state.get("right", {}).get("a_button", False)
            b_btn = pico_state.get("right", {}).get("b_button", False)
            ts_x = 0.0
            if a_btn and not b_btn:
                ts_x = 1.0
            elif b_btn and not a_btn:
                ts_x = -1.0
            self._waist_yaw += ts_x * self._waist_yaw_max_rate * 0.033
            self._waist_yaw = max(-self._waist_yaw_limit,
                                  min(self._waist_yaw_limit, self._waist_yaw))
            btn_str = "A" if ts_x > 0 else ("B" if ts_x < 0 else "-")
            self.waist_var.set(f"腰部: {self._waist_yaw:+.2f} rad  [{btn_str}]")


            result = self._ik.update(current_q, pico_state)


            if self._frame_count % 30 == 0 and self._ik is not None:
                self._debug_print_deltas(pico_state, current_q)


            waist_active = (pico_state.get("right", {}).get("a_button", False) or
                           pico_state.get("right", {}).get("b_button", False))
            if result["left"] is not None or result["right"] is not None or waist_active:
                self._write_sim_targets(result, current_q)
                self._frame_count += 1
                self.frame_var.set(str(self._frame_count))


            left_ok = result["left"] is not None
            right_ok = result["right"] is not None
            if left_ok and right_ok:
                self.ik_status_var.set("L+R 激活 ●")
            elif left_ok:
                self.ik_status_var.set("L 激活 ●")
            elif right_ok:
                self.ik_status_var.set("R 激活 ●")
            else:
                if self._ik.left_active or self._ik.right_active:
                    self.ik_status_var.set("待机 (握把键激活)")
                else:
                    self.ik_status_var.set("就绪 (等待激活)")


            if self._recording and self._rec_fh is not None:
                try:
                    frame = {
                        "ts": time.time(),
                        "arm": list(current_q),
                        "waist": self._waist_yaw,
                        "hand": self._read_sim_hand_joints(),
                    }
                    self._rec_fh.write(json.dumps(frame, ensure_ascii=False) + "\n")
                    self._rec_fh.flush()
                    self._rec_frames += 1
                    self.rec_status_var.set(f"● {self._rec_frames}帧")
                except Exception:
                    pass

        except Exception as e:
            self._log(f"遥操循环错误: {e}")

        self._reschedule()

    def _reschedule(self):

        if self._enabled and not self._stopping:
            self._timer_id = self.root.after(33, self._teleop_tick)


    def _debug_print_deltas(self, pico_state: dict, current_q: list[float]):

        ik = self._ik
        if ik is None:
            return
        for side in ("left", "right"):
            ctrl = pico_state.get(side, {})
            if not ctrl.get("active") or not ctrl.get("tracking_valid"):
                continue
            pos = ctrl.get("position", [0,0,0])
            anchor_pos = ik._left_anchor_pico_pos if side == "left" else ik._right_anchor_pico_pos
            anchor_ee = ik._left_anchor_ee if side == "left" else ik._right_anchor_ee

            if anchor_pos is None:
                self._log(f"DEBUG {side}: no anchor")
                continue

            dp_pico = [float(pos[i]) - float(anchor_pos[i]) for i in range(3)]
            dp_robot = (ik._R_pico_to_robot @ np.array(dp_pico)).tolist()

            cur_ee = ik._ik.get_ee_pose(np.array(current_q), side)
            tgt = ik._compute_target_se3(side, pos, ctrl.get("orientation", [0,0,0,1]))

            self._log(f"DEBUG {side}: pico={[round(v,3) for v in pos[:3]]} "
                      f"anchor={[round(v,3) for v in anchor_pos]} "
                      f"dp_robot={[round(v,3) for v in dp_robot]} "
                      f"curEE={[round(v,3) for v in cur_ee[:3,3]]} "
                      f"tgtEE={[round(v,3) for v in tgt[:3,3]]}")


    def _read_sim_arm_joints(self) -> list[float]:

        state = _read_json(SIM_STATE_FILE)
        positions = state.get("joint_positions_by_index", {})

        q = [0.0] * 10
        for i, name in enumerate(_ARM10_JOINT_NAMES):
            sim_idx = self._dof_name_map.get(name)
            if sim_idx is not None:
                try:
                    q[i] = float(positions.get(str(sim_idx), 0.0))
                except (TypeError, ValueError):
                    pass
        return q

    def _read_sim_waist_yaw(self) -> float:

        state = _read_json(SIM_STATE_FILE)
        positions = state.get("joint_positions_by_index", {})
        sim_idx = self._dof_name_map.get("waist_yaw_joint")
        if sim_idx is not None:
            try:
                return float(positions.get(str(sim_idx), 0.0))
            except (TypeError, ValueError):
                pass
        return 0.0

    def _read_sim_hand_joints(self) -> list[float]:

        state = _read_json(SIM_STATE_FILE)
        positions = state.get("joint_positions_by_index", {})

        q = [0.0] * len(_HAND_JOINT_NAMES)
        for i, name in enumerate(_HAND_JOINT_NAMES):
            sim_idx = self._dof_name_map.get(name)
            if sim_idx is not None:
                try:
                    q[i] = float(positions.get(str(sim_idx), 0.0))
                except (TypeError, ValueError):
                    pass
        return q


    def _read_pico_state(self) -> dict | None:

        try:
            if not PICO_STATE_FILE.is_file():
                return None
            raw = PICO_STATE_FILE.read_text(encoding="utf-8")
            state = json.loads(raw)
            ts = state.get("timestamp", 0)
            if time.time() - ts > 0.5:
                return None
            self._last_pico_ts = ts
            return state
        except Exception:
            return None

    def _update_pico_display(self, pico_state: dict):

        left = pico_state.get("left", {})
        right = pico_state.get("right", {})

        left_ok = left.get("tracking_valid", False)
        right_ok = right.get("tracking_valid", False)
        bridge_ok = pico_state.get("pico_bridge_running", False)

        if not bridge_ok and not left_ok and not right_ok:
            self.pico_status_var.set("未连接")
            self.pico_detail_var.set("L:---  R:---")
            return

        self.pico_status_var.set("已连接" if (left_ok or right_ok) else "搜索中...")

        left_str = "L:✓" if left_ok else "L:✗"
        right_str = "R:✓" if right_ok else "R:✗"
        if left.get("active"):
            left_str = "L:●"
        if right.get("active"):
            right_str = "R:●"
        self.pico_detail_var.set(f"{left_str}  {right_str}")


    def _write_sim_targets(self, ik_result: dict, current_q: list[float]):


        ctrl = _read_json(SIM_CONTROL_FILE)


        dof_map = ctrl.get("dof_name_map", self._dof_name_map)
        if dof_map:
            self._dof_name_map = dof_map


        jt = ctrl.get("joint_targets_by_index", {})


        for i, name in enumerate(_ARM10_JOINT_NAMES):
            sim_idx = dof_map.get(name)
            if sim_idx is None:
                continue

            side = "left" if i < 5 else "right"
            side_i = i if i < 5 else i - 5
            ik_targets = ik_result.get(side)

            if ik_targets is not None and side_i < len(ik_targets):
                jt[str(sim_idx)] = float(ik_targets[side_i])
            else:

                jt[str(sim_idx)] = float(current_q[i])


        waist_idx = dof_map.get("waist_yaw_joint")
        if waist_idx is not None:
            jt[str(waist_idx)] = self._waist_yaw

        ctrl["joint_targets_by_index"] = jt
        ctrl["mode"] = "manual"
        _write_json(SIM_CONTROL_FILE, ctrl)


    def _on_sensitivity(self, value: str):

        s = float(value)
        self.sens_label_var.set(f"{s:.1f}x")
        if self._ik is not None:
            self._ik.pos_gain = s
            self._ik.rot_gain = s * 0.33


    def _on_slider_change(self, idx: int, value: float):

        if self._slider_programmatic:
            return

        self._slider_value_labels[idx].set(f"{value: 6.3f}")

        if not self._enabled:
            self._write_sliders_to_sim()

    def _write_sliders_to_sim(self):

        ctrl = _read_json(SIM_CONTROL_FILE)
        dof_map = ctrl.get("dof_name_map", self._dof_name_map)
        if not dof_map:
            return
        self._dof_name_map = dof_map

        jt = ctrl.get("joint_targets_by_index", {})
        for i, name in enumerate(_ARM10_JOINT_NAMES):
            sim_idx = dof_map.get(name)
            if sim_idx is not None and i < len(self._slider_scale_vars):
                jt[str(sim_idx)] = self._slider_scale_vars[i].get()

        ctrl["joint_targets_by_index"] = jt
        ctrl["mode"] = "manual"
        _write_json(SIM_CONTROL_FILE, ctrl)

    def _sync_sliders_from_sim(self):

        state = _read_json(SIM_STATE_FILE)
        positions = state.get("joint_positions_by_index", {})
        if not positions:
            self._slider_status_var.set("无仿真数据")
            return

        self._slider_programmatic = True
        try:
            for i, name in enumerate(_ARM10_JOINT_NAMES):
                sim_idx = self._dof_name_map.get(name)
                if sim_idx is not None and i < len(self._slider_scale_vars):
                    val = float(positions.get(str(sim_idx), 0.0))
                    self._slider_scale_vars[i].set(val)
                    self._slider_value_labels[i].set(f"{val: 6.3f}")
        finally:
            self._slider_programmatic = False
        self._slider_status_var.set("✓ 已同步")

    def _zero_all_sliders(self):

        self._slider_programmatic = True
        try:
            for i in range(len(self._slider_scale_vars)):
                self._slider_scale_vars[i].set(0.0)
                self._slider_value_labels[i].set(" 0.000")
        finally:
            self._slider_programmatic = False
        if not self._enabled:
            self._write_sliders_to_sim()
        self._slider_status_var.set("已归零")


    def _toggle_recording(self):

        if self._recording:
            self._stop_recording()
        else:
            self._start_recording()

    def _start_recording(self):

        ts = time.strftime("%Y%m%d_%H%M%S")
        RECORDINGS_DIR.mkdir(parents=True, exist_ok=True)
        self._rec_file = RECORDINGS_DIR / f"pico_sim_rec_{ts}.jsonl"

        try:
            self._rec_fh = open(self._rec_file, "w", encoding="utf-8")
            header = {
                "version": 2,
                "mode": "r1ghand_sim_teleop",
                "rate_hz": 30,
                "arm_joint_names": _ARM10_JOINT_NAMES + ["waist_yaw_joint"],
                "hand_joint_names": _HAND_JOINT_NAMES,
                "start_ts": time.time(),
            }
            self._rec_fh.write(json.dumps(header, ensure_ascii=False) + "\n")
            self._rec_fh.flush()
            self._recording = True
            self._rec_frames = 0
            self.rec_btn.config(text="■ 停止录制")
            self.rec_status_var.set("● 0帧")
            self._log(f"录制中 → {self._rec_file.name}")
        except Exception as e:
            self._log(f"录制启动失败: {e}")
            self._rec_fh = None
            self._rec_file = None

    def _stop_recording(self):

        if not self._recording:
            return
        self._recording = False
        if self._rec_fh:
            footer = {"end_ts": time.time(), "frame_count": self._rec_frames}
            self._rec_fh.write(json.dumps(footer, ensure_ascii=False) + "\n")
            self._rec_fh.close()
            self._rec_fh = None
        self.rec_btn.config(text="● 录制")
        self.rec_status_var.set(f"已保存 {self._rec_frames}帧")
        if self._rec_file and self._rec_file.exists():
            self._play_file = str(self._rec_file)
            self.play_btn.config(state=tk.NORMAL)
        self._log(f"已保存 {self._rec_frames} 帧 → {self._rec_file}")

    def _browse_recording(self):

        from tkinter import filedialog
        path = filedialog.askopenfilename(
            initialdir=str(RECORDINGS_DIR),
            title="选择录制文件",
            filetypes=[("JSONL files", "*.jsonl"), ("JSON files", "*.json"), ("All", "*")])
        if path:
            self._play_file = path
            self.play_btn.config(state=tk.NORMAL)
            self.play_status_var.set(f"已选择: {Path(path).name}")
            self._log(f"已选择回放文件: {path}")

    def _start_playback(self):

        if self._playing:
            return

        rec_path = self._play_file
        if not rec_path:
            from tkinter import filedialog
            rec_path = filedialog.askopenfilename(
                initialdir=str(RECORDINGS_DIR),
                title="选择录制文件",
                filetypes=[("JSONL files", "*.jsonl"), ("JSON files", "*.json"), ("All", "*")])
            if not rec_path:
                return
            self._play_file = rec_path

        if not Path(rec_path).exists():
            self._log(f"回放文件不存在: {rec_path}")
            return

        try:
            self._play_load(rec_path)
        except Exception as e:
            self._log(f"回放加载失败: {e}")
            return


        if self._enabled:
            self._log("回放前暂停遥操")
            self._pause_teleop()

        self._play_speed = self.play_speed_var.get()
        self._playing = True
        self._play_index = 0
        self.play_btn.config(state=tk.DISABLED)
        self.play_stop_btn.config(state=tk.NORMAL)
        self.play_status_var.set("回放中 ▶")
        self._log(f"回放 {len(self._play_frames)} 帧 @ {self._play_speed}x")
        self._playback_tick()

    def _play_load(self, path: str):

        frames = []
        hand_frames = []
        waist = []
        with open(path, "r", encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    obj = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if "arm" not in obj:
                    continue
                arm = obj["arm"]


                if len(arm) >= 10:
                    frames.append([float(x) for x in arm[:10]])
                else:
                    frames.append([float(x) for x in arm] + [0.0] * (10 - len(arm)))
                hand_frames.append(obj.get("hand"))

                if "waist" in obj:
                    waist.append(float(obj["waist"]))
                elif len(arm) > 10:
                    waist.append(float(arm[10]))
                else:
                    waist.append(0.0)

        if not frames:
            raise ValueError("No arm data in recording")
        self._play_frames = frames
        self._play_hand_frames = hand_frames
        self._play_waist = waist
        has_hand = any(h is not None for h in hand_frames)
        self._log(f"已加载 {len(frames)} 帧 ({'含灵巧手' if has_hand else '仅手臂'})")

    def _write_playback_targets(self, arm_q: list[float], waist: float,
                                hand_q: list[float] | None):

        ctrl = _read_json(SIM_CONTROL_FILE)
        dof_map = ctrl.get("dof_name_map", self._dof_name_map)
        if dof_map:
            self._dof_name_map = dof_map

        jt = ctrl.get("joint_targets_by_index", {})

        for i, name in enumerate(_ARM10_JOINT_NAMES):
            sim_idx = dof_map.get(name)
            if sim_idx is not None and i < len(arm_q):
                jt[str(sim_idx)] = float(arm_q[i])

        waist_idx = dof_map.get("waist_yaw_joint")
        if waist_idx is not None:
            jt[str(waist_idx)] = float(waist)

        if hand_q:
            for j, name in enumerate(_HAND_JOINT_NAMES):
                sim_idx = dof_map.get(name)
                if sim_idx is not None and j < len(hand_q):
                    jt[str(sim_idx)] = float(hand_q[j])

        ctrl["joint_targets_by_index"] = jt
        ctrl["mode"] = "manual"
        _write_json(SIM_CONTROL_FILE, ctrl)

    def _playback_tick(self):

        if not self._playing:
            return

        total = len(self._play_frames)
        if self._play_index >= total:
            self._stop_playback()
            return

        arm_q = self._play_frames[self._play_index]
        waist = (self._play_waist[self._play_index]
                 if self._play_index < len(self._play_waist) else 0.0)
        hand_q = (self._play_hand_frames[self._play_index]
                  if self._play_index < len(self._play_hand_frames) else None)

        self._write_playback_targets(arm_q, waist, hand_q)
        self._play_index += 1

        self.play_status_var.set(f"回放中 ▶ {self._play_index}/{total}")


        interval = int(33 / max(self._play_speed, 0.1))
        self._timer_id = self.root.after(interval, self._playback_tick)

    def _stop_playback(self):

        self._playing = False
        self.play_btn.config(state=tk.NORMAL)
        self.play_stop_btn.config(state=tk.DISABLED)
        self.play_status_var.set("已停止")
        self._log("回放已停止")


    def _on_close(self):

        self._enabled = False
        self._stopping = False
        self._playing = False
        if self._recording:
            try:
                self._stop_recording()
            except Exception:
                pass
        if self._rec_fh:
            try:
                self._rec_fh.close()
            except Exception:
                pass
            self._rec_fh = None
        if self._ik is not None:
            try:
                self._ik._deactivate("left")
                self._ik._deactivate("right")
            except Exception:
                pass
        self._log("正在关闭...")
        self.root.destroy()


    def run(self):
        self.root.mainloop()


def main():
    app = PicoSimTeleop()
    app.run()


if __name__ == "__main__":
    main()

