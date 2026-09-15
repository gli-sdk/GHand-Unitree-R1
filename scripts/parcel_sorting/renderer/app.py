"""Main window (renderer process) — assembles the panels into a notebook and
pumps the IpcBus outbox on the Tk thread (the renderer's "message loop").

Electron mapping:
  main_process/*.py  == Electron main process (native: SHM bridge, EtherCAT,
                         gst-launch, analysis threads)
  renderer/*.py      == Electron renderer (Tk UI, no hardware access)
  IpcBus             == ipcMain/ipcRenderer (invoke = sync call,
                         emit/on + drain pump = async events)

Look & feel: industrial HMI console (dark charcoal + amber accent + status
LEDs + header/footer strips), styled entirely by renderer/theme.py.
"""

from __future__ import annotations

import time
import tkinter as tk
from tkinter import ttk

from main_process.ipc import IpcBus
from . import theme
from .error_window import ErrorWindow
from .panels import ArmPanel, CameraPanel, ConnectionPanel

DRAIN_INTERVAL_MS = 50
TAB_TITLES = {
    "connection": "连接",
    "arm": "手臂 (13 DOF)",
    "camera": "头部相机",
}


class ParcelSortingApp:
    def __init__(self, bus: IpcBus) -> None:
        self._bus = bus
        self._root = tk.Tk()
        self._root.title("快递分拣控制系统 — R1 + GHand5")
        # tall enough for the arm page: 2 top frames + 13 slider rows + footer
        self._root.geometry("1080x900")
        theme.apply_theme(self._root)

        self._error_window: ErrorWindow | None = None

        # ---- header strip (industrial console title bar) ----
        header = tk.Frame(self._root, bg=theme.HEADER_BG, height=46)
        header.pack(fill=tk.X)
        header.pack_propagate(False)
        tk.Label(header, text="快递分拣控制系统", bg=theme.HEADER_BG,
                 fg=theme.ACCENT, font=(theme.UI_FONT, 14, "bold")).pack(
                     side=tk.LEFT, padx=12, pady=8)
        tk.Label(header, text="Parcel Sorting · R1 + GHand5",
                 bg=theme.HEADER_BG, fg=theme.TEXT_DIM,
                 font=(theme.UI_FONT, 9)).pack(side=tk.LEFT, pady=10)
        self._clock = tk.Label(header, text="", bg=theme.HEADER_BG,
                               fg=theme.TEXT_DIM, font=(theme.UI_FONT, 9))
        self._clock.pack(side=tk.RIGHT, padx=12)

        # ---- notebook: 连接 / 手臂 (13 DOF, 含标定参考位) / 头部相机 ----
        notebook = ttk.Notebook(self._root)
        notebook.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)
        self._connection = ConnectionPanel(notebook, bus, self._open_error_window)
        self._arm = ArmPanel(notebook, bus)
        self._camera = CameraPanel(notebook, bus)
        notebook.add(self._connection, text=TAB_TITLES["connection"])
        notebook.add(self._arm, text=TAB_TITLES["arm"])
        notebook.add(self._camera, text=TAB_TITLES["camera"])

        # ---- footer strip ----
        footer = tk.Frame(self._root, bg=theme.HEADER_BG, height=24)
        footer.pack(side=tk.BOTTOM, fill=tk.X)
        footer.pack_propagate(False)
        tk.Label(footer, text="●", bg=theme.HEADER_BG, fg=theme.LED_OK,
                 font=("DejaVu Sans", 9)).pack(side=tk.LEFT, padx=(12, 4))
        tk.Label(footer, text="主进程服务运行中", bg=theme.HEADER_BG,
                 fg=theme.TEXT_DIM, font=(theme.UI_FONT, 8)).pack(side=tk.LEFT)
        tk.Label(footer, text="IPC: IpcBus · 50ms drain · 限速斜坡防猛冲",
                 bg=theme.HEADER_BG, fg=theme.TEXT_DIM,
                 font=(theme.UI_FONT, 8)).pack(side=tk.RIGHT, padx=12)

        self._root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._pump()
        self._tick_clock()

    # ---- renderer message loop ----
    def _pump(self) -> None:
        self._bus.drain()
        self._root.after(DRAIN_INTERVAL_MS, self._pump)

    def _tick_clock(self) -> None:
        self._clock.config(text=time.strftime("%Y-%m-%d %H:%M:%S"))
        self._root.after(1000, self._tick_clock)

    def _open_error_window(self) -> None:
        if self._error_window is not None and self._error_window.winfo_exists():
            self._error_window.deiconify()
            self._error_window.lift()
            return
        self._error_window = ErrorWindow(self._root, self._bus)

    def run(self) -> None:
        self._root.mainloop()

    def _on_close(self) -> None:
        self._root.destroy()
