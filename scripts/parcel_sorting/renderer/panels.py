"""Renderer panels (Tk) — pure UI, talks to services ONLY via IpcBus.

Mirrors Electron's renderer process: no hardware access, no blocking I/O —
every call is bus.invoke() (sync, cheap) and all async results arrive as bus
events delivered on the Tk thread by the app's drain pump.

UI language: Chinese (工业 HMI).  Joint / error names inside messages stay
English on purpose (per requirement 具体关节名不用中文写) — only the chrome
(buttons, labels, statuses) is localized here.
"""

from __future__ import annotations

import math
import tkinter as tk
from tkinter import ttk

from main_process.ipc import IpcBus
from . import theme

SIDE_NAMES = {"left": "左手", "right": "右手"}

# service messages stay English (technical detail); the UI speaks Chinese
HAND_OP_TEXT = {
    "connect": ("连接中…", "已连接", "连接失败"),
    "disconnect": ("断开中…", "已断开", "断开失败"),
    "preset": ("张开预设中…", "张开预设完成", "张开预设失败"),
}
TEST_STAGE_TEXT = {
    "open": "张开", "curl": "四指弯曲", "hold": "保持", "release": "松开",
    "done": "完成", "aborted": "已中止",
}


def _led_pair(parent, text: str = "") -> tuple[tk.Label, ttk.Label]:
    """A status LED + its text label, packed left-to-right."""
    row = ttk.Frame(parent)
    row.pack(side=tk.LEFT, padx=(10, 0))
    dot = theme.led(row)
    dot.pack(side=tk.LEFT)
    label = ttk.Label(row, text=text, foreground=theme.TEXT_DIM)
    label.pack(side=tk.LEFT, padx=(4, 0))
    return dot, label


# ------------------------------------------------------------ connection ----

class ConnectionPanel(ttk.Frame):
    """网卡刷新 / 总线扫描 / 分支偏移 + R1 同步 + 双手连接与灵巧手测试."""

    def __init__(self, master, bus: IpcBus, open_error_window) -> None:
        super().__init__(master, padding=8)
        self._bus = bus
        self._open_error_window = open_error_window

        # --- network ---
        net = ttk.LabelFrame(self, text="EtherCAT 网络")
        net.pack(fill=tk.X, pady=(0, 6))
        row = ttk.Frame(net)
        row.pack(fill=tk.X, padx=4, pady=4)
        ttk.Label(row, text="网卡：").pack(side=tk.LEFT)
        self._adapter_var = tk.StringVar(value="")
        self._adapter_cb = ttk.Combobox(row, textvariable=self._adapter_var,
                                        width=14, state="readonly")
        self._adapter_cb.pack(side=tk.LEFT, padx=(4, 2))
        ttk.Button(row, text="刷新", width=8,
                   command=self._refresh_adapters).pack(side=tk.LEFT, padx=2)
        ttk.Button(row, text="扫描总线", width=10,
                   command=self._scan_bus).pack(side=tk.LEFT, padx=2)
        ttk.Label(row, text="分支偏移：").pack(side=tk.LEFT, padx=(12, 2))
        self._offset_var = tk.StringVar(value="0")
        ttk.Spinbox(row, from_=0, to=8, width=4, textvariable=self._offset_var,
                    command=self._apply_config).pack(side=tk.LEFT)
        ttk.Button(row, text="应用", width=6,
                   command=self._apply_config).pack(side=tk.LEFT, padx=2)
        self._net_led, self._net_status = _led_pair(row)

        # --- R1 ---
        r1 = ttk.LabelFrame(self, text="R1 上半身（13 DOF 桥）")
        r1.pack(fill=tk.X, pady=(0, 6))
        r1row = ttk.Frame(r1)
        r1row.pack(fill=tk.X, padx=4, pady=4)
        self._sync_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(r1row, text="同步真机 R1（手臂 + 头部 + 腰部）",
                        variable=self._sync_var,
                        command=self._toggle_sync).pack(side=tk.LEFT)
        self._r1_led, self._r1_status = _led_pair(r1row, "同步关闭")

        # --- hands ---
        hands = ttk.LabelFrame(self, text="GHand5 灵巧手")
        hands.pack(fill=tk.X, pady=(0, 6))
        for side in ("left", "right"):
            self._build_hand_row(hands, side)

        test = ttk.LabelFrame(
            self, text="灵巧手测试（四指轻弯 · 拇指不动）")
        test.pack(fill=tk.X, pady=(0, 6))
        trow = ttk.Frame(test)
        trow.pack(fill=tk.X, padx=4, pady=4)
        ttk.Button(trow, text="测试左手", style="Accent.TButton",
                   command=lambda: self._start_test("left")).pack(
                       side=tk.LEFT, padx=2)
        ttk.Button(trow, text="测试右手", style="Accent.TButton",
                   command=lambda: self._start_test("right")).pack(
                       side=tk.LEFT, padx=2)
        ttk.Button(trow, text="全部中止",
                   command=self._abort_test).pack(side=tk.LEFT, padx=2)
        self._test_led, self._test_status = _led_pair(trow, "空闲")

        ttk.Button(self, text="错误分析窗口", style="Accent.TButton",
                   command=self._open_error_window).pack(anchor=tk.W,
                                                         pady=(0, 2))

        # --- events ---
        self._status_labels: dict[str, ttk.Label] = {
            "left": self._left_status, "right": self._right_status}
        self._status_leds: dict[str, tk.Label] = {
            "left": self._left_led, "right": self._right_led}
        self._bus.on("hand.op.done", self._on_hand_op)
        self._bus.on("hand.test.progress", self._on_test_progress)
        self._bus.on("r1.status", self._on_r1_status)

        self._refresh_adapters()
        cfg = self._bus.invoke("hand.get_config")
        if cfg.get("ok"):
            self._adapter_var.set(cfg.get("adapter", ""))
            self._offset_var.set(str(cfg.get("slave_offset", 0)))

    def _build_hand_row(self, parent, side: str) -> None:
        frame = ttk.LabelFrame(parent, text=SIDE_NAMES[side])
        frame.pack(fill=tk.X, padx=4, pady=2)
        row = ttk.Frame(frame)
        row.pack(fill=tk.X, padx=4, pady=3)
        ttk.Button(row, text="连接", width=9,
                   command=lambda s=side: self._connect(s)).pack(
                       side=tk.LEFT, padx=1)
        ttk.Button(row, text="断开", width=9,
                   command=lambda s=side: self._disconnect(s)).pack(
                       side=tk.LEFT, padx=1)
        ttk.Button(row, text="张开预设", width=10,
                   command=lambda s=side: self._preset(s)).pack(
                       side=tk.LEFT, padx=1)
        ttk.Button(row, text="清除故障", width=10,
                   command=lambda s=side: self._clear_faults(s)).pack(
                       side=tk.LEFT, padx=1)
        led, status = _led_pair(row, "未连接")
        if side == "left":
            self._left_led, self._left_status = led, status
        else:
            self._right_led, self._right_status = led, status

    # ---- network ----
    def _refresh_adapters(self) -> None:
        res = self._bus.invoke("hand.list_adapters")
        if not res.get("ok"):
            return
        names = [a["name"] for a in res.get("adapters", [])]
        self._adapter_cb["values"] = names
        current = self._adapter_var.get()
        if names and not current:
            up = [a["name"] for a in res.get("adapters", []) if a["up"]]
            self._adapter_var.set((up or names)[0])

    def _apply_config(self) -> None:
        try:
            offset = int(self._offset_var.get())
        except ValueError:
            offset = 0
        res = self._bus.invoke("hand.set_config",
                               {"adapter": self._adapter_var.get(),
                                "slave_offset": offset})
        if res.get("ok"):
            self._net_status.config(
                text=f"网卡 {self._adapter_var.get()} · 分支偏移 {offset}",
                foreground=theme.LED_OK)
            theme.set_led(self._net_led, theme.LED_OK)

    def _scan_bus(self) -> None:
        self._net_status.config(text="正在扫描总线…", foreground=theme.LED_INFO)
        theme.set_led(self._net_led, theme.LED_INFO)
        self._bus.invoke("hand.scan")

    # ---- R1 ----
    def _toggle_sync(self) -> None:
        if self._sync_var.get():
            res = self._bus.invoke("r1.enable")
            if not res.get("ok"):
                self._sync_var.set(False)
                self._r1_status.config(
                    text=f"开启失败：{res.get('message', '')}",
                    foreground=theme.LED_FAULT)
                theme.set_led(self._r1_led, theme.LED_FAULT)
        else:
            self._bus.invoke("r1.disable")

    def _on_r1_status(self, p: dict) -> None:
        enabled = bool(p.get("enabled"))
        self._sync_var.set(enabled)
        if enabled:
            self._r1_status.config(text="同步已开启（限速斜坡激活）",
                                   foreground=theme.LED_OK)
            theme.set_led(self._r1_led, theme.LED_OK)
        else:
            self._r1_status.config(
                text="同步关闭" + (
                    f"：{p.get('message')}" if p.get("message") else ""),
                foreground=theme.LED_FAULT)
            theme.set_led(self._r1_led, theme.LED_FAULT)

    # ---- hands ----
    def _connect(self, side: str) -> None:
        self._status_labels[side].config(text=HAND_OP_TEXT["connect"][0],
                                         foreground=theme.LED_INFO)
        theme.set_led(self._status_leds[side], theme.LED_INFO)
        self._bus.invoke("hand.connect", {"side": side})

    def _disconnect(self, side: str) -> None:
        self._status_labels[side].config(text=HAND_OP_TEXT["disconnect"][0],
                                         foreground=theme.LED_INFO)
        theme.set_led(self._status_leds[side], theme.LED_INFO)
        self._bus.invoke("hand.disconnect", {"side": side})

    def _preset(self, side: str) -> None:
        self._status_labels[side].config(text=HAND_OP_TEXT["preset"][0],
                                         foreground=theme.LED_INFO)
        theme.set_led(self._status_leds[side], theme.LED_INFO)
        self._bus.invoke("hand.preset", {"side": side, "pose": "open"})

    def _clear_faults(self, side: str) -> None:
        self._bus.invoke("hand.clear_faults", {"side": side})

    def _start_test(self, side: str) -> None:
        self._bus.invoke("hand.dexterity_test", {"side": side})

    def _abort_test(self) -> None:
        self._bus.invoke("hand.abort_test", {"side": "left"})
        self._bus.invoke("hand.abort_test", {"side": "right"})

    def _on_hand_op(self, p: dict) -> None:
        op, side = p.get("op"), p.get("side")
        ok, msg = bool(p.get("ok")), str(p.get("message", ""))
        if op == "scan":
            if ok:
                text = "扫描完成"
                data = p.get("data") or {}
                sugg = data.get("suggested_offset")
                if sugg is not None and data.get("hand_indices"):
                    self._offset_var.set(str(sugg))
                    self._bus.invoke("hand.set_config",
                                     {"adapter": self._adapter_var.get(),
                                      "slave_offset": int(sugg)})
                    text += f"，分支偏移已应用 {sugg}"
                self._net_status.config(text=text[:160],
                                        foreground=theme.LED_OK)
                theme.set_led(self._net_led, theme.LED_OK)
            else:
                self._net_status.config(text=("扫描失败：" + msg) if msg
                                        else "扫描失败",
                                        foreground=theme.LED_FAULT)
                theme.set_led(self._net_led, theme.LED_FAULT)
        elif op in HAND_OP_TEXT and side in self._status_labels:
            _pend, ok_text, fail_text = HAND_OP_TEXT[op]
            if ok:
                text, color = ok_text, theme.LED_OK
            else:
                text = fail_text + (f"：{msg}" if msg else "")
                color = theme.LED_FAULT
            self._status_labels[side].config(text=text, foreground=color)
            theme.set_led(self._status_leds[side], color)
        elif op == "dexterity_test":
            if ok:
                self._test_status.config(text="测试完成", foreground=theme.LED_OK)
                theme.set_led(self._test_led, theme.LED_OK)
            else:
                self._test_status.config(
                    text=("测试中止/失败" + (f"：{msg}" if msg else "")),
                    foreground=theme.LED_FAULT)
                theme.set_led(self._test_led, theme.LED_FAULT)
        elif op == "clear_faults":
            if ok:
                self._test_status.config(text="故障已清除", foreground=theme.LED_OK)
                theme.set_led(self._test_led, theme.LED_OK)
            else:
                self._test_status.config(
                    text=("清除失败" + (f"：{msg}" if msg else "")),
                    foreground=theme.LED_FAULT)
                theme.set_led(self._test_led, theme.LED_FAULT)
            self._bus.invoke("error.emit",
                             {"line": f"op: {msg}", "tag": "op"})
        elif op == "reconfig":
            self._test_status.config(text=msg, foreground=theme.LED_WARN)

    def _on_test_progress(self, p: dict) -> None:
        side = p.get("side")
        stage = str(p.get("stage", ""))
        msg = p.get("message", "")
        stage_text = TEST_STAGE_TEXT.get(stage, stage)
        self._test_status.config(
            text=f"{SIDE_NAMES.get(side, side)}：{stage_text} {msg}",
            foreground=theme.LED_INFO)
        theme.set_led(self._test_led, theme.LED_INFO)


# ------------------------------------------------------------------ camera ----

STREAM_LABELS = {"img": "全景 (img)", "left": "左目 (left)",
                 "right": "右目 (right)"}


class CameraPanel(ttk.Frame):
    def __init__(self, master, bus: IpcBus) -> None:
        super().__init__(master, padding=8)
        self._bus = bus
        self._status: dict[str, ttk.Label] = {}
        self._leds: dict[str, tk.Label] = {}

        tip = ttk.Label(self, text="启动 gst-launch-1.0 视频窗口"
                                   "（R1 头部相机 UDP 端口 5001 / 5002 / 5003）",
                        style="Dim.TLabel")
        tip.pack(anchor=tk.W, pady=(0, 6))
        for name in ("img", "left", "right"):
            frame = ttk.LabelFrame(self, text=STREAM_LABELS[name])
            frame.pack(fill=tk.X, pady=3)
            row = ttk.Frame(frame)
            row.pack(fill=tk.X, padx=4, pady=4)
            ttk.Button(row, text="启动", width=7,
                       command=lambda n=name: self._start(n)).pack(
                           side=tk.LEFT, padx=2)
            ttk.Button(row, text="停止", width=7,
                       command=lambda n=name: self._stop(n)).pack(
                           side=tk.LEFT, padx=2)
            led, status = _led_pair(row, "已停止")
            self._status[name] = status
            self._leds[name] = led
        ttk.Button(self, text="停止全部视频流",
                   command=self._stop_all).pack(anchor=tk.W, pady=(6, 0))

        self._bus.on("camera.state", self._on_state)

    def _start(self, name: str) -> None:
        self._status[name].config(text="启动中…", foreground=theme.LED_INFO)
        theme.set_led(self._leds[name], theme.LED_INFO)
        self._bus.invoke("camera.start", {"name": name})

    def _stop(self, name: str) -> None:
        self._bus.invoke("camera.stop", {"name": name})

    def _stop_all(self) -> None:
        self._bus.invoke("camera.stop_all")

    def _on_state(self, p: dict) -> None:
        name = p.get("name")
        if name not in self._status:
            return
        running = bool(p.get("running"))
        self._status[name].config(
            text="运行中" if running else "已停止",
            foreground=theme.LED_OK if running else theme.TEXT_DIM)
        theme.set_led(self._leds[name],
                      theme.LED_OK if running else theme.LED_IDLE)


# ----------------------------------------------------------------- head ref ----

class HeadRefPanel(ttk.LabelFrame):
    """标定参考位（头部+腰部，手眼标定用）— 与原 GUI 同布局：📌 记住当前位 /
    🎯 回参考位（头+腰）+ 内联状态标签，放在手臂页顶部。"""

    def __init__(self, master, bus: IpcBus) -> None:
        super().__init__(master, text="标定参考位（头部+腰部，手眼标定用）")
        self._bus = bus

        row = ttk.Frame(self)
        row.pack(fill=tk.X, padx=4, pady=4)
        ttk.Button(row, text="📌 记住当前位为参考位", style="Accent.TButton",
                   command=self._save).pack(side=tk.LEFT, padx=2)
        ttk.Button(row, text="🎯 回参考位（头+腰）",
                   command=self._go).pack(side=tk.LEFT, padx=2)
        self._status = ttk.Label(row, text="参考位文件: data/head_ref.json",
                                 foreground="gray")
        self._status.pack(side=tk.LEFT, padx=8)

        self._bus.on("head_ref.status", self._on_status)
        self._refresh_stored()

    def _stored_text(self, d: dict) -> str:
        """'p=+12.3° y=-5.0° w=+0.0°' — 与原 GUI 相同的格式。"""
        def deg(k):
            try:
                return f"{math.degrees(float(d[k])):+.1f}°"
            except (KeyError, TypeError, ValueError):
                return "?"
        w_txt = (f" w={deg('waist_yaw')}" if "waist_yaw" in d else "")
        return f"p={deg('head_pitch')} y={deg('head_yaw')}{w_txt}"

    def _refresh_stored(self) -> None:
        res = self._bus.invoke("head_ref.get")
        if res.get("exists"):
            self._status.config(
                text="已存参考位 " + self._stored_text(res.get("data", {})),
                foreground="green")
        else:
            self._status.config(text="参考位文件: data/head_ref.json",
                                foreground="gray")

    def _save(self) -> None:
        self._bus.invoke("head_ref.save")

    def _go(self) -> None:
        self._bus.invoke("head_ref.go")

    def _on_status(self, p: dict) -> None:
        ok = bool(p.get("ok"))
        op = str(p.get("op", ""))
        msg = str(p.get("message", ""))
        if ok:
            # 与原 GUI 相同的成功文案（值取自刚写入/刚下发的参考位文件）
            res = self._bus.invoke("head_ref.get")
            d = res.get("data", {}) if res.get("exists") else {}
            if op == "save":
                text = "已记住参考位 " + self._stored_text(d)
            else:
                text = "已命令回参考位 " + self._stored_text(d)
            color = "green"
        else:
            text = ("保存失败" if op == "save" else "回参考位失败") \
                + (f"：{msg}" if msg else "")
            color = theme.LED_FAULT
        self._status.config(text=text, foreground=color)


# ------------------------------------------------------------------ home -------

class HomePanel(ttk.LabelFrame):
    """设置原点 / 返回原点 — 与原 GUI（PICO 页 pico_row_home）同语义：
    🏠 记住当前双臂+腰为原点（持久化，两程序共用同一文件）/
    ↩ 返回原点（~2s 平滑插值回原点，回程中滑块跟随，不能猛冲）。
    放在手臂页顶部，标定参考位框之下。"""

    def __init__(self, master, bus: IpcBus) -> None:
        super().__init__(master, text="原点（双臂 + 腰，持久化）")
        self._bus = bus

        row = ttk.Frame(self)
        row.pack(fill=tk.X, padx=4, pady=4)
        ttk.Button(row, text="🏠 设置原点", style="Accent.TButton",
                   command=self._save).pack(side=tk.LEFT, padx=2)
        ttk.Button(row, text="↩ 返回原点",
                   command=self._go).pack(side=tk.LEFT, padx=2)
        self._status = ttk.Label(row, text="", foreground="gray")
        self._status.pack(side=tk.LEFT, padx=8)

        self._bus.on("home.status", self._on_status)
        self._bus.on("home.progress", self._on_progress)
        self._refresh_stored()

    def _stored_text(self, d: dict) -> str:
        """'L=[…] R=[…] w=+0.0°'（角度显示，同标定参考位框的格式）。"""
        try:
            degs = [math.degrees(float(v)) for v in d["arm_q"]]
        except (KeyError, TypeError, ValueError):
            return "?"
        lst = ",".join(f"{v:+.1f}" for v in degs[:5])
        rst = ",".join(f"{v:+.1f}" for v in degs[5:])
        w = d.get("waist_yaw")
        w_txt = (f" w={math.degrees(float(w)):+.1f}°"
                 if isinstance(w, (int, float)) else "")
        return f"L=[{lst}] R=[{rst}]{w_txt}"

    def _refresh_stored(self) -> None:
        res = self._bus.invoke("home.get")
        if res.get("exists"):
            self._status.config(
                text="已存原点 " + self._stored_text(res.get("data", {})),
                foreground="green")
        else:
            self._status.config(
                text=f"原点文件: {res.get('file', 'tmp/r1ghand_home.json')}",
                foreground="gray")

    def _save(self) -> None:
        self._bus.invoke("home.save")

    def _go(self) -> None:
        self._status.config(text="回原点中...", foreground=theme.LED_INFO)
        res = self._bus.invoke("home.go")
        if not res.get("ok"):
            self._status.config(
                text="返回原点失败：" + str(res.get("message", "")),
                foreground=theme.LED_FAULT)

    def _on_status(self, p: dict) -> None:
        ok = bool(p.get("ok"))
        op = str(p.get("op", ""))
        msg = str(p.get("message", ""))
        if op == "save":
            if ok:
                # 与原 GUI 相同的成功文案
                text, color = "原点已设置 ✓（已持久化，含腰）", "green"
            else:
                text, color = "设置原点失败" + (f"：{msg}" if msg else ""), \
                    theme.LED_FAULT
        else:   # go
            if ok:
                text, color = "已回原点 ✓", "green"
            else:
                text, color = "返回原点失败" + (f"：{msg}" if msg else ""), \
                    theme.LED_FAULT
        self._status.config(text=text, foreground=color)

    def _on_progress(self, p: dict) -> None:
        self._status.config(text=f"回原点中... {int(p.get('percent', 0))}%",
                            foreground=theme.LED_INFO)


# ------------------------------------------------------------------ arm -------

class ArmPanel(ttk.Frame):
    """13-DOF R1 手臂 — 与原 GUI 同布局：标定参考位框在页顶，下方是
    设置原点/返回原点框，再往下为 [关节名 + 水平滑块] 的竖排列表（一行
    一个关节）。滑块只更新主进程侧的目标值，由主进程 100Hz 限速斜坡保证
    平滑运动（不能猛冲）；同步开启时吸附真机位姿，回原点过程中跟随刷新。
    R1 同步关闭时滑块禁用。"""

    def __init__(self, master, bus: IpcBus) -> None:
        super().__init__(master, padding=8)
        self._bus = bus
        self._programmatic = False
        self._enabled = False
        self._sliders: dict[str, tk.Scale] = {}

        limits_res = self._bus.invoke("r1.get_limits")
        self._limits = limits_res.get("limits", {}) if limits_res.get("ok") else {}

        # 标定参考位：与原始 GUI 一样放在手臂页顶部
        self._head_ref = HeadRefPanel(self, bus)
        self._head_ref.pack(fill=tk.X, pady=(0, 4))

        # 设置原点 / 返回原点：紧随标定参考位（原 GUI 的 pico_row_home 语义）
        self._home = HomePanel(self, bus)
        self._home.pack(fill=tk.X, pady=(0, 4))

        # 滑块列表：全关节名 + 水平滑块（同原 GUI 的竖排布局）
        for name in list(self._limits.keys()):
            self._build_joint_row(self, name)

        self._bus.on("r1.status", self._on_r1_status)
        self._bus.on("head_ref.status", self._on_head_ref_status)
        self._bus.on("home.progress", self._on_home_progress)

    def _build_joint_row(self, parent, name: str) -> None:
        lo, hi = self._limits.get(name, (-3.14, 3.14))
        row = ttk.Frame(parent)
        row.pack(fill=tk.X, padx=4, pady=2)
        # 全关节名保持英文（与错误分析一致，关节名不用中文）
        ttk.Label(row, text=name, width=28).pack(side=tk.LEFT)
        slider = tk.Scale(row, from_=lo, to=hi, resolution=0.001,
                          orient=tk.HORIZONTAL, length=280,
                          state=tk.DISABLED,
                          command=lambda v, n=name: self._on_slider(n, v))
        theme.style_scale(slider)
        slider.pack(side=tk.LEFT, fill=tk.X, expand=True)
        self._sliders[name] = slider

    def _on_slider(self, name: str, value: str) -> None:
        if self._programmatic:
            return
        try:
            rad = float(value)
        except ValueError:
            return
        self._bus.invoke("r1.set_target", {"name": name, "rad": rad})

    def _snap_to_real(self) -> None:
        """镜像真实位姿到滑块（同步开启时）；目标值由主进程 enable() 自
        行对齐真实位姿，这里只刷新滑块显示。"""
        res = self._bus.invoke("r1.snapshot")
        if not res.get("ok"):
            return
        positions = res.get("positions") or {}
        if not any(positions.values()):
            return
        self._programmatic = True
        try:
            for name, slider in self._sliders.items():
                if name in positions:
                    slider.set(float(positions[name]))
        finally:
            self._programmatic = False

    def _on_r1_status(self, p: dict) -> None:
        enabled = bool(p.get("enabled"))
        self._enabled = enabled
        state = tk.NORMAL if enabled else tk.DISABLED
        for slider in self._sliders.values():
            slider.config(state=state)
        if enabled:
            self._snap_to_real()   # sliders reflect the pose enable() synced to

    def _on_home_progress(self, p: dict) -> None:
        """返回原点过程中滑块跟随插值位姿（原 GUI 的 _pico_return_tick 行为，
        每 33ms 一次）。"""
        positions = p.get("positions") or {}
        if not positions:
            return
        self._programmatic = True
        try:
            for name, slider in self._sliders.items():
                if name in positions:
                    slider.set(float(positions[name]))
        finally:
            self._programmatic = False

    def _on_head_ref_status(self, p: dict) -> None:
        """'回参考位' 已改目标值 — 同步镜像到滑块（原 GUI 的行为）。"""
        if not p.get("ok") or p.get("op") != "go" or not self._enabled:
            return
        res = self._bus.invoke("r1.snapshot")
        targets = res.get("targets", {}) if res.get("ok") else {}
        self._programmatic = True
        try:
            for name, slider in self._sliders.items():
                if name in targets:
                    slider.set(float(targets[name]))
        finally:
            self._programmatic = False
