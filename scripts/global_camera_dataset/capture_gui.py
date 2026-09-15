#!/usr/bin/env python3
"""全局相机数据集采集 — 小界面（Tk, 工业 HMI 风）。

流程:
  开始采集  -> 同步内参快照 + 建会话目录 + 后台线程取流, 画面实时刷新
  确认采集  -> 保存当前显示帧 (raw 原始帧 + K/D 鱼眼矫正帧成对保存, 命名可选)
  停止采集  -> 结束会话, 可再点开始采集开新会话

复用 capture_dataset.py 的内参快照/矫正/会话命名函数；取流在后台线程,
Tk 主线程 50ms 轮询最新帧刷新画面, 界面不卡。

采集前提(缺一不可): ① 关掉 GUI 里的「img全景」视频窗口(同端口两接收者互抢流);
② 保持手机 APP 预览页打开(机器人只在此时推流)。
"""
import argparse
import json
import threading
import tkinter as tk
from tkinter import messagebox

import cv2
import numpy as np
from PIL import Image, ImageTk

from capture_dataset import (CALIB_SRC, FRAME_H, FRAME_W, StreamReader,
                             load_K_D, make_undistort_maps, new_session_dir,
                             sync_intrinsics)

# ---- HMI 配色（与快递分拣控制台同风格: 深灰底 + 琥珀强调色）----
BG = "#1e2126"
PANEL_BG = "#262a30"
HEADER_BG = "#14161a"
TEXT = "#d8d8d8"
TEXT_DIM = "#8a8f98"
ACCENT = "#f0a500"
LED_OK = "#33cc66"
LED_WARN = "#f0c040"
LED_ERR = "#e04f4f"
LED_IDLE = "#5a6068"
UI_FONT = "DejaVu Sans"

DISPLAY_W, DISPLAY_H = 960, 540   # 预览画面缩放尺寸(原始 1280x720 等比)
JPEG_Q = 95


class CaptureThread(threading.Thread):
    """后台取流线程: 持续拉最新帧, Tk 主线程轮询 latest 刷新画面。"""

    def __init__(self, port: int):
        super().__init__(daemon=True, name="dataset-capture")
        self.port = port
        # 注意不能叫 self._stop: 会遮蔽 Thread 内置方法 _stop(), join() 内部会调用它
        self._stop_event = threading.Event()
        self.reader = None
        self.latest = None      # 最新原始帧 (720,1280,3) BGR
        self.seq = 0            # 帧序号, 递增表示新帧
        self.stream_ok = False
        self.error = None

    def run(self):
        try:
            self.reader = StreamReader(port=self.port, warmup=15, timeout_s=5.0)
            while not self._stop_event.is_set():
                frame = self.reader.read_frame()
                if frame is None:
                    self.stream_ok = False
                    continue
                self.stream_ok = True
                self.latest = frame
                self.seq += 1
        except Exception as e:  # gst 退出/端口被占等
            if not self._stop_event.is_set():
                self.error = str(e)
                self.stream_ok = False

    def stop(self):
        self._stop_event.set()
        self.join(timeout=8)
        if self.reader is not None:
            self.reader.close()   # killpg, 幂等
        self.join(timeout=3)


class CaptureApp:
    def __init__(self, root: tk.Tk, args):
        self.root = root
        self.args = args
        self.thread = None
        self.session_dir = None
        self.manifest = None
        self.maps = None
        self.count = 0
        self._shown_seq = -1
        self._shown_frame = None   # 当前显示帧的全分辨率副本(确认采集保存它)
        self._photo = None

        root.title("全局相机数据集采集 — R1 全景 img 5001")
        root.configure(bg=BG)
        root.resizable(False, False)

        # ---- 顶栏 ----
        header = tk.Frame(root, bg=HEADER_BG, height=42)
        header.pack(fill=tk.X)
        header.pack_propagate(False)
        tk.Label(header, text="全局相机数据集采集", bg=HEADER_BG, fg=ACCENT,
                 font=(UI_FONT, 13, "bold")).pack(side=tk.LEFT, padx=12, pady=8)
        tk.Label(header, text="img 5001 · 1280x720@30Hz · 146° 鱼眼 · 内参矫正",
                 bg=HEADER_BG, fg=TEXT_DIM, font=(UI_FONT, 9)).pack(
                     side=tk.LEFT, pady=10)
        self._led = tk.Label(header, text="●", bg=HEADER_BG, fg=LED_IDLE,
                             font=("DejaVu Sans", 10))
        self._led.pack(side=tk.RIGHT, padx=(0, 6))
        self._state_var = tk.StringVar(value="空闲")
        tk.Label(header, textvariable=self._state_var, bg=HEADER_BG,
                 fg=TEXT_DIM, font=(UI_FONT, 9)).pack(side=tk.RIGHT, padx=(0, 12))

        body = tk.Frame(root, bg=BG)
        body.pack(fill=tk.BOTH, expand=True, padx=8, pady=8)

        # ---- 左侧: 实时画面 ----
        self._canvas = tk.Canvas(body, width=DISPLAY_W, height=DISPLAY_H,
                                 bg="#000000", highlightthickness=1,
                                 highlightbackground=PANEL_BG)
        self._canvas.pack(side=tk.LEFT)
        self._img_id = self._canvas.create_image(0, 0, anchor=tk.NW)

        # ---- 右侧: 控制面板 ----
        panel = tk.Frame(body, bg=BG, width=330)
        panel.pack(side=tk.LEFT, fill=tk.Y, padx=(8, 0))
        panel.pack_propagate(False)

        ctrl = tk.LabelFrame(panel, text="控制", bg=PANEL_BG, fg=TEXT,
                             font=(UI_FONT, 9, "bold"), padx=8, pady=6)
        ctrl.pack(fill=tk.X)
        self._btn_start = tk.Button(ctrl, text="开始采集", bg=ACCENT, fg="#14161a",
                                    activebackground="#ffb520", font=(UI_FONT, 11, "bold"),
                                    command=self._start)
        self._btn_start.pack(fill=tk.X, pady=(0, 4))
        self._btn_save = tk.Button(ctrl, text="确认采集（保存当前帧）", bg="#2f6f3f",
                                   fg="#ffffff", font=(UI_FONT, 11, "bold"),
                                   state=tk.DISABLED, command=self._save)
        self._btn_save.pack(fill=tk.X, pady=(0, 4))
        self._btn_stop = tk.Button(ctrl, text="停止采集", bg="#5a3030", fg="#ffffff",
                                   font=(UI_FONT, 10), state=tk.DISABLED,
                                   command=self._stop)
        self._btn_stop.pack(fill=tk.X)

        tk.Label(ctrl, text="场景名(可选)", bg=PANEL_BG, fg=TEXT_DIM,
                 font=(UI_FONT, 8)).pack(anchor=tk.W, pady=(6, 0))
        self._session_var = tk.StringVar(value=args.session)
        tk.Entry(ctrl, textvariable=self._session_var, bg="#1a1d21",
                 fg=TEXT, insertbackground=TEXT).pack(fill=tk.X, pady=(2, 0))
        tk.Label(ctrl, text="帧命名(可选, 留空自动编号 0001.jpg)", bg=PANEL_BG,
                 fg=TEXT_DIM, font=(UI_FONT, 8)).pack(anchor=tk.W, pady=(6, 0))
        self._name_var = tk.StringVar()
        tk.Entry(ctrl, textvariable=self._name_var, bg="#1a1d21",
                 fg=TEXT, insertbackground=TEXT).pack(fill=tk.X, pady=(2, 0))

        sess = tk.LabelFrame(panel, text="会话", bg=PANEL_BG, fg=TEXT,
                             font=(UI_FONT, 9, "bold"), padx=8, pady=6)
        sess.pack(fill=tk.X, pady=(8, 0))
        self._dir_var = tk.StringVar(value="未开始")
        tk.Label(sess, textvariable=self._dir_var, bg=PANEL_BG, fg=ACCENT,
                 font=(UI_FONT, 8), wraplength=290, justify=tk.LEFT).pack(anchor=tk.W)
        self._count_var = tk.StringVar(value="已保存: 0")
        tk.Label(sess, textvariable=self._count_var, bg=PANEL_BG, fg=TEXT,
                 font=(UI_FONT, 10, "bold")).pack(anchor=tk.W, pady=(4, 0))
        self._last_var = tk.StringVar(value="最近: —")
        tk.Label(sess, textvariable=self._last_var, bg=PANEL_BG, fg=TEXT_DIM,
                 font=(UI_FONT, 8), wraplength=290, justify=tk.LEFT).pack(anchor=tk.W)

        cal = tk.LabelFrame(panel, text="内参（采集时使用）", bg=PANEL_BG, fg=TEXT,
                            font=(UI_FONT, 9, "bold"), padx=8, pady=6)
        cal.pack(fill=tk.X, pady=(8, 0))
        self._cal_var = tk.StringVar(value="K/D: 待开始采集后加载")
        tk.Label(cal, textvariable=self._cal_var, bg=PANEL_BG, fg=TEXT_DIM,
                 font=(UI_FONT, 8), justify=tk.LEFT, wraplength=290).pack(anchor=tk.W)
        self._src_var = tk.StringVar(value="源: %s" % CALIB_SRC)
        tk.Label(cal, textvariable=self._src_var, bg=PANEL_BG, fg=TEXT_DIM,
                 font=(UI_FONT, 8), justify=tk.LEFT, wraplength=290).pack(anchor=tk.W)

        # ---- 底栏 ----
        footer = tk.Frame(root, bg=HEADER_BG, height=26)
        footer.pack(side=tk.BOTTOM, fill=tk.X)
        footer.pack_propagate(False)
        tk.Label(footer, text="前提: 关闭 GUI 的 img 全景窗口 · 手机 APP 预览页保持打开",
                 bg=HEADER_BG, fg=TEXT_DIM, font=(UI_FONT, 8)).pack(side=tk.LEFT, padx=12)

        root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._poll()

    # ---- 主线程 50ms 轮询: 刷新画面 + 状态 ----
    def _poll(self):
        t = self.thread
        if t is not None:
            if t.seq != self._shown_seq and t.latest is not None:
                self._shown_seq = t.seq
                self._shown_frame = t.latest.copy()
                img = Image.fromarray(self._shown_frame[:, :, ::-1]).resize(
                    (DISPLAY_W, DISPLAY_H), Image.BILINEAR)
                self._photo = ImageTk.PhotoImage(img)
                self._canvas.itemconfig(self._img_id, image=self._photo)
            if t.error:
                self._set_state("错误: %s" % t.error[:60], LED_ERR)
                self._btn_save.config(state=tk.DISABLED)
            elif t.stream_ok:
                self._set_state("采集中 — 点「确认采集」保存当前帧", LED_OK)
                self._btn_save.config(state=tk.NORMAL)
            else:
                self._set_state("等待推流 — 检查手机 APP 预览页 / GUI 窗口", LED_WARN)
        self.root.after(50, self._poll)

    def _set_state(self, text, color):
        self._state_var.set(text)
        self._led.config(fg=color)

    # ---- 开始采集 ----
    def _start(self):
        if self.thread is not None and self.thread.is_alive():
            return
        try:
            digests = sync_intrinsics()
        except FileNotFoundError as e:
            messagebox.showerror("内参缺失", str(e))
            return
        self.session_dir = new_session_dir(self._session_var.get().strip())
        (self.session_dir / "raw").mkdir(parents=True)
        (self.session_dir / "undistorted").mkdir()
        self.manifest = self.session_dir / "manifest.jsonl"
        with open(self.manifest, "w", encoding="utf-8") as f:
            f.write("# " + json.dumps({
                "session": self.session_dir.name,
                "created": __import__("time").strftime("%Y-%m-%d %H:%M:%S"),
                "calib_source": str(CALIB_SRC),
                "calib_sha256": digests,
                "frame": [FRAME_W, FRAME_H],
                "balance": self.args.balance,
                "note": "raw 为权威数据; undistorted 为 K/D 矫正副本",
            }, ensure_ascii=False) + "\n")
        K, D = load_K_D(CALIB_SRC)
        self.maps = make_undistort_maps(K, D, balance=self.args.balance)
        self._cal_var.set("fx=%.2f  fy=%.2f\ncx=%.2f  cy=%.2f\nD=%s\nK sha256: %s…"
                          % (K[0, 0], K[1, 1], K[0, 2], K[1, 2],
                             np.round(D.ravel(), 5).tolist(),
                             digests["fisheye_K.npy"][:12]))
        self.count = 0
        self._dir_var.set("目录: %s" % self.session_dir)
        self._count_var.set("已保存: 0")
        self._last_var.set("最近: —")
        self._btn_start.config(state=tk.DISABLED)
        self._btn_stop.config(state=tk.NORMAL)
        self.thread = CaptureThread(self.args.port)
        self.thread.start()
        self._set_state("采集中 — 等待画面…", LED_WARN)

    # ---- 确认采集: 保存当前显示帧 ----
    def _save(self):
        if self.session_dir is None or self._shown_frame is None:
            messagebox.showwarning("无法保存", "还没有画面帧，请先开始采集并等画面出现")
            return
        name = self._next_name()
        und = cv2.remap(self._shown_frame, self.maps[0], self.maps[1],
                        interpolation=cv2.INTER_LINEAR)
        raw_dir, und_dir = self.session_dir / "raw", self.session_dir / "undistorted"
        cv2.imwrite(str(raw_dir / name), self._shown_frame,
                    [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_Q])
        cv2.imwrite(str(und_dir / name), und,
                    [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_Q])
        with open(self.manifest, "a", encoding="utf-8") as f:
            f.write(json.dumps({
                "seq": self.count + 1,
                "ts": __import__("time").strftime("%Y-%m-%d %H:%M:%S"),
                "raw": "raw/%s" % name,
                "undistorted": "undistorted/%s" % name,
            }) + "\n")
        self.count += 1
        self._count_var.set("已保存: %d" % self.count)
        self._last_var.set("最近: raw/%s (+ undistorted)" % name)

    def _next_name(self):
        """命名规则: 填写了则用自定义名(重名加 _2/_3), 留空自动编号 NNNN.jpg。"""
        base = self._name_var.get().strip()
        if not base:
            return "%04d.jpg" % (self.count + 1)
        base = base.replace("/", "_").replace("\\", "_")
        if not base.lower().endswith(".jpg"):
            base += ".jpg"
        stem, ext = base[:-4], base[-4:]
        i = 2
        while (self.session_dir / "raw" / base).exists():
            base = "%s_%d%s" % (stem, i, ext)
            i += 1
        return base

    # ---- 停止/退出 ----
    def _stop(self):
        if self.thread is not None and self.thread.is_alive():
            self.thread.stop()
        self.thread = None
        self._btn_start.config(state=tk.NORMAL)
        self._btn_stop.config(state=tk.DISABLED)
        self._btn_save.config(state=tk.DISABLED)
        self._set_state("已停止（会话共 %d 张）" % self.count, LED_IDLE)

    def _on_close(self):
        self._stop()
        self.root.destroy()


def main():
    ap = argparse.ArgumentParser(description="全局相机数据集采集 — 小界面")
    ap.add_argument("--port", type=int, default=5001, help="img 流端口")
    ap.add_argument("--session", default="", help="场景名默认值(可在界面改)")
    ap.add_argument("--balance", type=float, default=1.0,
                    help="矫正 balance: 0=针孔裁剪, 1=保留全视场(默认)")
    args = ap.parse_args()

    root = tk.Tk()
    CaptureApp(root, args)
    root.mainloop()


if __name__ == "__main__":
    main()
