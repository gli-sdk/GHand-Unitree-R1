#!/usr/bin/env python3
"""生成手眼标定用 ArUco 标记打印图（贴硬板，手持被相机看）。

用法:  python3 generate_aruco.py [--dict 6X6_250] [--id 0] [--len 0.08] [--dpi 300]

生成 PNG: 标记边长 --len(米) 按 --dpi 换算成像素 + 白边（便于检测和裁切）。
打印时选「100% / 实际大小」，禁止「适应页面」；打好后量黑色外框边长，
与 --len 不符就按比例调整打印缩放（或直接把实际边长传给采集脚本的
--marker-len，例如 7.6cm → 0.076，量得准比打印准更重要）。
"""
import argparse
from pathlib import Path

import cv2
import numpy as np

OUT_DIR = Path(__file__).resolve().parent


def main():
    ap = argparse.ArgumentParser(description="生成 ArUco 标记打印图")
    ap.add_argument("--dict", default="6X6_250")
    ap.add_argument("--id", type=int, default=0)
    ap.add_argument("--len", type=float, default=0.08, help="标记边长(米)")
    ap.add_argument("--dpi", type=int, default=300, help="打印分辨率(换算像素用)")
    ap.add_argument("--margin", type=float, default=1.5,
                    help="白边宽度 = 标记边长的倍数")
    args = ap.parse_args()

    try:
        aruco_dict = getattr(cv2.aruco, f"DICT_{args.dict}")
    except AttributeError:
        print(f"未知字典 {args.dict}，可用: DICT_4X4_50/5X5_100/6X6_250/7X7_250 等")
        return
    dictionary = cv2.aruco.Dictionary_get(aruco_dict)

    px = int(round(args.len / 0.0254 * args.dpi))  # 边长 → 像素
    marker = cv2.aruco.drawMarker(dictionary, args.id, px)
    m = int(round(args.margin * px))
    canvas = np.full((px + 2 * m, px + 2 * m), 255, np.uint8)
    canvas[m:m + px, m:m + px] = marker

    name = f"aruco_{args.dict}_id{args.id}_{int(args.len * 100)}cm.png"
    cv2.imwrite(str(OUT_DIR / name), canvas)
    print(f"已生成 {name}  ({canvas.shape[1]}x{canvas.shape[0]}px @ {args.dpi}dpi)")
    print(f"打印: 100% 原尺寸、关闭「适应页面」，黑边应为 {args.len * 100:.0f}cm；")
    print("打印后量实际边长，采集时用 --marker-len <实际米数>（如 7.6cm → 0.076）")


if __name__ == "__main__":
    main()
