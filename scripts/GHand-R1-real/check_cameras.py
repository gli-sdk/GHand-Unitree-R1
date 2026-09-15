#!/usr/bin/env python3
"""查看本机 USB 摄像头画面(多摄像头并列同窗显示)。

用法:
  python3 check_cameras.py                # 默认只看名字含 icspring 的(刚接的两个)
  python3 check_cameras.py --name ""      # 列出并显示所有能出图的摄像头
  python3 check_cameras.py --name HP      # 只看 HP 内置摄像头

原理:
  按 /sys/class/video4linux/video*/name 找设备(名字含 --name 即命中),
  逐个用 V4L2 打开试读一帧,能出图的合并到同一个窗口显示——
  采集/元数据双节点设备中不出图的那个节点会被自动跳过。

操作: Q 或 ESC 退出。
"""
import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np

V4L = "/sys/class/video4linux"


def find_candidates(name_kw):
    """返回 [(index, dev_name), ...],按 /dev/videoN 序号排序。"""
    out = []
    for p in sorted(Path(V4L).glob("video*")):
        try:
            dev_name = (p / "name").read_text().strip()
        except OSError:
            continue
        if name_kw in dev_name:
            out.append((int(p.name[len("video"):]), dev_name))
    return out


def open_first_streaming(index, dev_name):
    """打开 /dev/video{index},成功读到帧则返回 (cap, W, H),否则 None。"""
    cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
    if not cap.isOpened():
        return None
    for _ in range(10):
        ok, frame = cap.read()
        if ok:
            h, w = frame.shape[:2]
            return cap, w, h
    cap.release()
    return None


def main():
    ap = argparse.ArgumentParser(description="查看本机摄像头画面(并列显示)")
    ap.add_argument("--name", default="icspring",
                    help="按设备名关键字筛选,传空串看全部 (默认: icspring)")
    args = ap.parse_args()

    cams = []  # (index, dev_name, cap, w, h)
    for index, dev_name in find_candidates(args.name):
        got = open_first_streaming(index, dev_name)
        if got is None:
            print(f"video{index} ({dev_name}): 打不开或不出图,跳过")
            continue
        cap, w, h = got
        cams.append((index, dev_name, cap, w, h))
        print(f"video{index} ({dev_name}): OK  {w}x{h}")

    if not cams:
        print(f"没有找到名字含 {args.name!r} 且能出图的摄像头,退出")
        sys.exit(1)

    for _, _, cap, _, _ in cams:
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)

    title = f"cameras ({len(cams)}): " + ", ".join(f"video{i}" for i, *_ in cams)
    cv2.namedWindow(title, cv2.WINDOW_NORMAL)

    print("=" * 60)
    print(title)
    print("Q / ESC = 退出")
    print("=" * 60)

    try:
        while True:
            panels = []
            for index, dev_name, cap, w, h in cams:
                ok, frame = cap.read()
                if not ok:
                    break
                cv2.putText(frame, f"video{index} {w}x{h}", (8, 22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                panels.append(frame)
            if len(panels) != len(cams):
                print("读取失败,退出")
                break

            if len(panels) == 1:
                disp = panels[0]
            else:  # 两路横拼,更多路排成方形网格
                n = len(panels)
                cols = int(np.ceil(np.sqrt(n)))
                rows = int(np.ceil(n / cols))
                heights = [p.shape[0] for p in panels]
                cell_h = max(heights)
                padded = [cv2.copyMakeBorder(
                    p, 0, cell_h - p.shape[0], 0, 0, cv2.BORDER_CONSTANT) for p in panels]
                rows_out = []
                for r in range(rows):
                    band = padded[r * cols:(r + 1) * cols]
                    rows_out.append(np.hstack(band))
                disp = np.vstack(rows_out)

            cv2.imshow(title, disp)
            key = cv2.waitKey(30) & 0xFF
            if key in (ord("q"), ord("Q"), 27):
                break
    finally:
        cv2.destroyAllWindows()
        for _, _, cap, _, _ in cams:
            cap.release()
        time.sleep(0.3)  # 等窗口真正销毁,避免进程挂起


if __name__ == "__main__":
    main()
