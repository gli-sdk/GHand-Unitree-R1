#!/usr/bin/env python3
"""采集棋盘格标定图（R1 全景相机 5001 流，鱼眼内参标定用）。

用法:  python3 capture_intrinsics.py [--port 5001] [--board 9 6] [--square 0.03]

准备（缺一不可）:
  1) 关掉 GUI 里的「img全景」视频窗口（同一端口两个接收者会互相抢流），
     GUI 本体继续开着即可（标定期间不用动机械臂）。
  2) 保持手机 APP 预览页打开 —— 机器人只在此时推流。
  3) 棋盘格打印后贴硬板（纸打印会翘边导致角点误差）。

操作:
  拖动棋盘: 覆盖画面中心/四角/边缘，不同远近、不同倾斜、绕光轴旋转。
            鱼眼相机尤其要覆盖画面边缘和四个角（畸变最严重处）。
  SPACE = 手动保存当前帧（仅角点检出成功时），Q = 退出。
  --auto: 自动挑选保存 —— 板够大、静止约 0.1s（静止阈值随板大小自适应，
          近处大板允许几像素抖动）、且与上次保存的角点构图变化够大
          （移动或转动）时才自动拍；按 3x3 画面分区每区最多 3 张（近处
          大板横跨多区、不设分区配额）+ 近/中/远三档各最多 10 张，
          采满 --max-samples 自动退出。用法: 慢慢移动/转动棋盘格，
          画面左上会实时显示等待原因（未停稳/间隔中/构图重复/分区满等），
          照做即可。

建议 25 张以上；边缘/角落至少各 5 张。保存目录: images_intrinsics/
"""
import argparse
import time
from pathlib import Path

import cv2
import numpy as np

from common import StreamReader

OUT_DIR = Path(__file__).resolve().parent / "images_intrinsics"
MIN_DIAG_PX = 150      # 自动模式: 板对角像素至少这么大(太远/太小不采)
MIN_SHIFT_PX = 25.0    # 自动模式: 与上次保存相比角点平均位移需超过(px)
ZONE_MAX = 3           # 自动模式: 3x3 分区每区最多保存张数
STEADY_FRAMES = 3      # 自动模式: 连续静止帧数(防运动模糊)
NEAR_DIAG_PX = 400     # 自动模式: 对角≥此值算「近」
MID_DIAG_PX = 200      # 自动模式: 对角≥此值算「中」，否则「远」
BIN_MAX = 10           # 自动模式: 近/中/远每档最多保存张数
STEADY_REL = 0.010     # 自动模式: 静止阈值=板对角x此比例(自适应，近处放宽)
STEADY_ABS = 0.8       # 自动模式: 静止阈值下限(px)


def main():
    ap = argparse.ArgumentParser(description="采集 R1 全景相机棋盘格标定图")
    ap.add_argument("--port", type=int, default=5001)
    ap.add_argument("--board", type=int, nargs=2, default=(9, 6),
                    help="棋盘格内角点数 (列, 行)")
    ap.add_argument("--square", type=float, default=0.03, help="棋盘格边长(米)")
    ap.add_argument("--out", type=Path, default=OUT_DIR)
    ap.add_argument("--auto", action="store_true",
                    help="自动挑选保存（静止+构图变化+分区覆盖达标自动拍）")
    ap.add_argument("--max-samples", type=int, default=30,
                    help="自动模式保存上限，达到后自动退出")
    ap.add_argument("--min-interval", type=float, default=1.5,
                    help="自动模式两次保存的最小间隔(秒)")
    args = ap.parse_args()

    board = tuple(args.board)
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    existing = sorted(out_dir.glob("img_*.jpg"))
    count = len(existing)

    reader = StreamReader(args.port)
    cv2.namedWindow("capture intrinsics", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("capture intrinsics", 960, 540)

    print("=" * 60)
    print("棋盘格内角点:", board, " 格子边长:", args.square, "m")
    if args.auto:
        print(f"AUTO 自动挑选: 静止{STEADY_FRAMES}帧(阈值随板大小自适应) + "
              f"构图变化{MIN_SHIFT_PX:.0f}px + 每区≤{ZONE_MAX}张(近处大板不限) + "
              f"近/中/远各≤{BIN_MAX}张，采满 {args.max_samples} 张自动退出")
    print("SPACE=手动保存(需角点检出)  Q=退出")
    print("提示: 边缘/角落要覆盖；保持手机 APP 预览页开启")
    print("=" * 60)

    last_full_detect = 0.0
    last_det_t = -1.0          # 最近一次检出成功时刻(-1=从未)
    det_corners = None
    det_ok = False
    # 自动挑选状态
    prev_corners = None       # 上一帧角点(判静止)
    steady_cnt = 0            # 连续静止帧数
    last_save_t = 0.0         # 上次保存时刻
    last_save_corners = None  # 上次保存时的角点(构图变化去重)
    zone_cnt = [[0] * 3 for _ in range(3)]  # 3x3 画面分区已保存张数
    bin_cnt = [0, 0, 0]       # 近/中/远 已保存张数

    def do_save(frame, c, centroid, diag, zone, bin_i, auto):
        """保存一帧并更新自动挑选状态。"""
        nonlocal count, last_save_t, last_save_corners
        path = out_dir / f"img_{count + 1:03d}.jpg"
        cv2.imwrite(str(path), frame)
        count += 1
        last_save_t = time.monotonic()
        last_save_corners = c.copy()
        zone_cnt[zone[0]][zone[1]] += 1
        bin_cnt[bin_i] += 1
        print(f"[{count}] {'自动' if auto else '手动'}保存 {path.name}  "
              f"板中心=({centroid[0]:.0f},{centroid[1]:.0f})px "
              f"对角={diag:.0f}px{('近','中','远')[bin_i]} 区域({zone[0]},{zone[1]})")
    try:
        while True:
            frame = reader.read_frame()
            centroid = diag = zone = None
            bin_i = 1  # 近/中/远 档位，默认中
            c = None
            if frame is None:
                disp = None
                steady_cnt = max(0, steady_cnt - 1)  # 容忍偶发丢帧，不直接清零
            else:
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                det_ok = False
                det_corners = None
                # 每帧先在小图上快速筛选（FAST_CHECK），
                # 每 1.5 秒做一次小图完整检测兜底（鱼眼角落/近处大板 FAST_CHECK 可能漏）
                small = cv2.resize(gray, None, fx=0.5, fy=0.5,
                                   interpolation=cv2.INTER_AREA)
                fast_flags = (cv2.CALIB_CB_ADAPTIVE_THRESH
                              + cv2.CALIB_CB_FAST_CHECK)
                ret, corners = cv2.findChessboardCorners(small, board, fast_flags)
                # 刚检出过的板(尤其近处大板)FAST_CHECK 容易漏 → 立即全检测兜底
                if not ret and (time.monotonic() - last_full_detect > 1.5
                                or 0.0 < time.monotonic() - last_det_t < 2.0):
                    last_full_detect = time.monotonic()
                    ret, corners = cv2.findChessboardCorners(
                        small, board, cv2.CALIB_CB_ADAPTIVE_THRESH
                        + cv2.CALIB_CB_NORMALIZE_IMAGE)
                if ret:
                    last_det_t = time.monotonic()
                    corners = corners.reshape(-1, 2) / 0.5
                    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
                    corners = cv2.cornerSubPix(gray, corners.reshape(-1, 1, 2),
                                               (5, 5), (-1, -1), crit)
                    det_corners, det_ok = corners, True
                disp = frame.copy()
                auto_go = False
                if det_ok:
                    cv2.drawChessboardCorners(disp, board, det_corners, True)
                    c = det_corners.reshape(-1, 2)
                    centroid = c.mean(axis=0)
                    diag = float(np.linalg.norm(c.max(axis=0) - c.min(axis=0)))
                    # 与上一帧的平均角点位移 → 判静止（防运动模糊）
                    if prev_corners is not None:
                        move_px = float(np.linalg.norm(c - prev_corners, axis=1).mean())
                    else:
                        move_px = 1e9
                    prev_corners = c.copy()
                    # 静止阈值随板大小自适应: 近处大板手抖就是几像素，
                    # 固定 1px 会导致近端永远判成"没停稳"而拍不到
                    steady_thr = max(STEADY_ABS, STEADY_REL * diag)
                    if diag >= MIN_DIAG_PX and move_px < steady_thr:
                        steady_cnt += 1
                    else:
                        steady_cnt = 0
                    # 近/中/远三档，各自独立配额，防止远端把名额吃光
                    if diag >= NEAR_DIAG_PX:
                        bin_i = 0
                    elif diag >= MID_DIAG_PX:
                        bin_i = 1
                    else:
                        bin_i = 2
                    # 3x3 分区: 自动模式哪个区覆盖不足就拍哪里，手动只做统计
                    zone = (min(int(centroid[1] // (frame.shape[0] / 3)), 2),
                            min(int(centroid[0] // (frame.shape[1] / 3)), 2))
                    if args.auto:
                        t_ok = time.monotonic() - last_save_t >= args.min_interval
                        if last_save_corners is None:
                            shift_ok = True
                        else:
                            shift_ok = float(np.linalg.norm(
                                c - last_save_corners, axis=1).mean()) >= MIN_SHIFT_PX
                        # 大板(近处)横跨多个分区，分区归属无意义 → 不设分区配额
                        zone_ok = (zone_cnt[zone[0]][zone[1]] < ZONE_MAX
                                   or diag >= NEAR_DIAG_PX)
                        auto_go = (steady_cnt >= STEADY_FRAMES and t_ok and shift_ok
                                   and zone_ok
                                   and bin_cnt[bin_i] < BIN_MAX
                                   and count < args.max_samples)
                        if auto_go:
                            cv2.putText(disp, "AUTO SAVING...", (20, 120),
                                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
                        else:
                            # 实时显示卡在哪个条件，方便排查
                            why = []
                            if steady_cnt < STEADY_FRAMES:
                                why.append(f"未停稳{steady_cnt}/{STEADY_FRAMES}")
                            if not t_ok:
                                why.append("间隔中")
                            if not shift_ok:
                                why.append("构图重复")
                            if not zone_ok:
                                why.append("分区满")
                            if bin_cnt[bin_i] >= BIN_MAX:
                                why.append("该档满")
                            if count >= args.max_samples:
                                why.append("总数满")
                            if why:
                                cv2.putText(disp, "等待: " + "/".join(why),
                                            (20, 120), cv2.FONT_HERSHEY_SIMPLEX,
                                            0.9, (0, 255, 255), 2)
                        cv2.putText(disp, f"近/中/远: {bin_cnt[0]}/{bin_cnt[1]}/{bin_cnt[2]}"
                                    f"  当前:{('近', '中', '远')[bin_i]}",
                                    (20, 160), cv2.FONT_HERSHEY_SIMPLEX,
                                    0.8, (255, 255, 0), 2)
                    cv2.putText(disp, "DETECTED  SPACE=save" + (" (AUTO)" if args.auto else ""),
                                (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
                else:
                    steady_cnt = max(0, steady_cnt - 1)  # 容忍偶发漏检，不直接清零
                    cv2.putText(disp, "not detected", (20, 40),
                                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
                cv2.putText(disp, f"saved: {count}", (20, 80),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
                if auto_go:
                    do_save(frame, c, centroid, diag, zone, bin_i, auto=True)
                    if count >= args.max_samples:
                        print(f"已达自动保存上限 {args.max_samples} 张，自动退出。")
                        break

            if disp is None:
                disp = 255 * np.ones((720, 1280, 3), dtype="uint8")
                cv2.putText(disp, "NO FRAME - 检查 APP 预览页 / 端口", (200, 360),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 3)
            cv2.imshow("capture intrinsics", disp)
            key = cv2.waitKey(30) & 0xFF
            if key == ord("q"):
                break
            if key == ord(" "):
                if det_ok and frame is not None:
                    do_save(frame, c, centroid, diag, zone, bin_i, auto=False)
                else:
                    print("未检测到棋盘角点，未保存 —— 整板是否入镜？有无反光/模糊？")
    finally:
        reader.close()
        cv2.destroyAllWindows()

    print("-" * 60)
    if args.auto:
        print("3x3 画面分区覆盖(行=上/中/下, 列=左/中/右):")
        for row in zone_cnt:
            print("  " + " ".join(str(v) for v in row))
        print(f"近/中/远(对角≥{NEAR_DIAG_PX}/{MID_DIAG_PX}/{MIN_DIAG_PX}px): "
              f"{bin_cnt[0]}/{bin_cnt[1]}/{bin_cnt[2]}")
    print(f"共 {count} 张。下一步: python3 calibrate_intrinsics.py "
          f"--board {board[0]} {board[1]} --square {args.square}")
    if count < 15:
        print("警告: 建议 25 张以上，且边缘/角落区域各至少 5 张。")


if __name__ == "__main__":
    main()
