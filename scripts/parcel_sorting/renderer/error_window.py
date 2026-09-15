"""Error-analysis window (renderer side) — subscribes to error.message events
and renders them color-coded by tag on a dark console.

All analysis lives in the main process (main_process/error_service.py); this
window is a pure view.  The message CONTENT stays English on purpose (per
requirement 具体关节名不用中文写) — only the window chrome is Chinese.
"""

from __future__ import annotations

import tkinter as tk
from tkinter import ttk

from main_process.ipc import IpcBus
from . import theme

TAG_COLORS = {
    "fault": "#ff5252",      # red
    "warn": "#ffab00",       # amber
    "recover": "#00c853",    # green
    "info": "#8b959d",       # gray
    "op": "#4fc3f7",         # blue
    "heartbeat": "#6b737b",  # dim gray
}


class ErrorWindow(tk.Toplevel):
    def __init__(self, master, bus: IpcBus) -> None:
        super().__init__(master)
        self._bus = bus
        self.configure(bg=theme.BG)
        self.title("错误分析 — R1 + GHand5")
        self.geometry("900x520")

        bar = ttk.Frame(self, padding=4)
        bar.pack(fill=tk.X)
        ttk.Button(bar, text="开始", width=8,
                   command=self._start).pack(side=tk.LEFT, padx=2)
        ttk.Button(bar, text="停止", width=8,
                   command=self._stop).pack(side=tk.LEFT, padx=2)
        ttk.Button(bar, text="清空视图", width=10,
                   command=self._clear).pack(side=tk.LEFT, padx=2)
        self._state_led = theme.led(bar)
        self._state_led.pack(side=tk.LEFT, padx=(8, 2))
        self._state_label = ttk.Label(bar, text="已停止",
                                      foreground=theme.TEXT_DIM)
        self._state_label.pack(side=tk.LEFT)
        ttk.Label(bar, text="（消息内容为英文关节名，按需求）",
                  style="Dim.TLabel").pack(side=tk.RIGHT, padx=6)

        self._text = tk.Text(self, wrap=tk.WORD, state=tk.DISABLED,
                             bg=theme.CONSOLE_BG, fg=theme.TEXT,
                             insertbackground=theme.TEXT,
                             selectbackground=theme.ACCENT,
                             selectforeground=theme.HEADER_BG,
                             relief=tk.FLAT, font=("DejaVu Sans Mono", 9),
                             padx=6, pady=4)
        scroll = ttk.Scrollbar(self, command=self._text.yview)
        self._text.configure(yscrollcommand=scroll.set)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)
        self._text.pack(fill=tk.BOTH, expand=True, padx=(4, 0), pady=(0, 4))
        for tag, color in TAG_COLORS.items():
            self._text.tag_configure(tag, foreground=color)

        self._bus.on("error.message", self._on_message)
        self._start()
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    def _start(self) -> None:
        self._bus.invoke("error.start")
        self._state_label.config(text="运行中", foreground=theme.LED_OK)
        theme.set_led(self._state_led, theme.LED_OK)

    def _stop(self) -> None:
        self._bus.invoke("error.stop")
        self._state_label.config(text="已停止", foreground=theme.TEXT_DIM)
        theme.set_led(self._state_led, theme.LED_IDLE)

    def _clear(self) -> None:
        self._text.configure(state=tk.NORMAL)
        self._text.delete("1.0", tk.END)
        self._text.configure(state=tk.DISABLED)

    def _append(self, line: str, tag: str) -> None:
        self._text.configure(state=tk.NORMAL)
        self._text.insert(tk.END, line + "\n", TAG_COLORS.get(tag, "info"))
        self._text.see(tk.END)
        self._text.configure(state=tk.DISABLED)

    def _on_message(self, p: dict) -> None:
        self._append(str(p.get("line", "")), str(p.get("tag", "info")))

    def _on_close(self) -> None:
        # closing the view stops the analysis; re-open + 开始 restarts it
        self._stop()
        self.destroy()
