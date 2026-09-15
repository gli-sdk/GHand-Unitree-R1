#!/usr/bin/env python3
"""用采集的棋盘格图标定 R1 全景相机的鱼眼内参。

用法:  python3 calibrate_intrinsics.py [--images images_intrinsics] [--board 9 6] [--square 0.03]

流程:
  1) 多尺度角点检测（鱼眼画面边缘棋盘角点常检不出，逐级缩小重试）
  2) cv2.fisheye.calibrate 求鱼眼模型 K(3x3)/D(4,1)（Kannala-Brandt）
  3) 同数据用针孔模型 (cv2.calibrateCamera) 对照，验证"必须用鱼眼模型"的结论
  4) 结果保存到 calib/fisheye_K.npy、fisheye_D.npy、intrinsics.txt

判读:
  - 鱼眼 RMS < 1.5px 即达手眼标定可用精度；< 1.0px 优秀（博客说的 <0.5px 对
    鱼眼 720p 偏乐观，边缘角点残差天然偏大）。
  - 若某张图单帧 RMS 明显偏大，建议删掉重采（抖动/反光/边缘拉伸会污染整体解）。
"""
import argparse
from pathlib import Path

import cv2
import numpy as np

IMG_DIR = Path(__file__).resolve().parent / "images_intrinsics"
OUT_DIR = Path(__file__).resolve().parent / "calib"
OUT_DIR.mkdir(parents=True, exist_ok=True)


def detect_board(gray, board):
    """多尺度棋盘角点检测，返回 (N,2) 浮点角点（原图分辨率），失败返回 None。"""
    for scale in (1.0, 0.75, 0.5, 0.35):
        img = gray if scale == 1.0 else cv2.resize(
            gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        ret, corners = cv2.findChessboardCorners(
            img, board, cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ret:
            corners = corners.reshape(-1, 2) / scale
            crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 60, 0.001)
            refined = cv2.cornerSubPix(gray, corners.reshape(-1, 1, 2),
                                       (11, 11), (-1, -1), crit)
            return refined.reshape(-1, 2)
    return None


def main():
    ap = argparse.ArgumentParser(description="R1 全景相机鱼眼内参标定")
    ap.add_argument("--images", type=Path, default=IMG_DIR)
    ap.add_argument("--board", type=int, nargs=2, default=(9, 6))
    ap.add_argument("--square", type=float, default=0.03)
    args = ap.parse_args()

    board = tuple(args.board)
    cols, rows = board
    # cv2.fisheye.calibrate 要求角点为 (N,1,3) 通道形式（(N,3) 会触发类型断言失败）
    objp = np.zeros((cols * rows, 1, 3), np.float32)
    objp[:, 0, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * args.square

    files = sorted(Path(args.images).glob("img_*.jpg"))
    if not files:
        print(f"未找到标定图（{args.images}/img_*.jpg）。请先运行 capture_intrinsics.py")
        return

    objpoints, imgpoints, used = [], [], []
    for f in files:
        img = cv2.imread(str(f))
        if img is None:
            print(f"[跳过] 读取失败 {f.name}")
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners = detect_board(gray, board)
        if corners is None:
            print(f"[未检出角点] {f.name} —— 建议重采或删除")
            continue
        objpoints.append(objp)
        imgpoints.append(corners.reshape(-1, 1, 2).astype(np.float32))
        used.append(f.name)
    n = len(used)
    print(f"检出角点: {n}/{len(files)} 张")
    if n < 8:
        print("张数不足 8，无法稳定标定。请补采（建议 25+，覆盖边缘/角落）。")
        return

    h, w = gray.shape[:2]
    img_size = (w, h)

    # ---- 鱼眼模型 (Kannala-Brandt) ----
    K_f = np.eye(3)
    D_f = np.zeros((4, 1))
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6)
    flags_f = cv2.fisheye.CALIB_FIX_SKEW + cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC
    rms_f, K_f, D_f, rvecs, tvecs = cv2.fisheye.calibrate(
        objpoints, imgpoints, img_size, K_f, D_f, flags=flags_f, criteria=crit)

    # ---- 针孔模型对照 ----
    ret_p, K_p, D_p, _, _ = cv2.calibrateCamera(
        objpoints, imgpoints, img_size, None, None, flags=cv2.CALIB_FIX_K3)

    # ---- 逐张重投影误差 ----
    print("\n逐张重投影 RMS (px):")
    print(f"{'image':<14}{'fisheye':>10}{'pinhole':>10}")
    per_f, per_p = [], []
    for i, name in enumerate(used):
        pf, _ = cv2.fisheye.projectPoints(objpoints[i], rvecs[i], tvecs[i], K_f, D_f)
        e_f = np.linalg.norm(pf.reshape(-1, 2) - imgpoints[i].reshape(-1, 2), axis=1).mean()
        # 针孔侧同样用逐张外参重投影，对比才公平
        _, _, _, rv_p, tv_p = cv2.calibrateCamera([objpoints[i]], [imgpoints[i]],
                                                  img_size, K_p, D_p,
                                                  flags=cv2.CALIB_USE_INTRINSIC_GUESS)
        pp, _ = cv2.projectPoints(objpoints[i], rv_p[0], tv_p[0], K_p, D_p)
        e_p = np.linalg.norm(pp.reshape(-1, 2) - imgpoints[i].reshape(-1, 2), axis=1).mean()
        per_f.append(e_f)
        per_p.append(e_p)
        print(f"{name:<14}{e_f:>10.2f}{e_p:>10.2f}")

    print(f"\n整体 RMS: 鱼眼 {rms_f:.3f} px  |  针孔 {np.mean(per_p):.3f} px")
    print("\n鱼眼 K:\n", np.array2string(K_f, precision=3, suppress_small=True))
    print("鱼眼 D:", np.array2string(D_f.ravel(), precision=5, suppress_small=True))
    print("针孔 K:\n", np.array2string(K_p, precision=3, suppress_small=True))
    print(f"针孔 D: {np.round(D_p.ravel(), 5)}")
    print(f"焦距估算: fx={K_f[0,0]:.1f}px fy={K_f[1,1]:.1f}px "
          f"(720p、146° 视场下预期 fx≈400~500px)")

    # ---- 结论 ----
    ratio = float(np.mean(per_f)) / max(float(np.mean(per_p)), 1e-9)
    print("\n结论:")
    if ratio < 0.8:
        print(f"  鱼眼误差仅为针孔的 {ratio:.0%} → 该相机必须用鱼眼模型，与博主说法一致。")
    else:
        print(f"  两模型误差接近（鱼眼/针孔 = {ratio:.0%}），鱼眼模型仍以 {rms_f:.2f}px 达标。")
    if rms_f < 1.0:
        print(f"  鱼眼 RMS {rms_f:.2f}px < 1.0px：优秀，可直接用于手眼标定。")
    elif rms_f < 1.5:
        print(f"  鱼眼 RMS {rms_f:.2f}px 在 1.0~1.5px：可接受，手眼精度仍主要受手部姿态噪声限制。")
    else:
        print(f"  鱼眼 RMS {rms_f:.2f}px 偏大：删除重投影误差最大的图片后重跑，"
              "或补采更多边缘/角落视角。")
    if per_f:
        worst_i = int(np.argmax(per_f))
        print(f"  误差最大图片: {used[worst_i]} ({per_f[worst_i]:.2f}px)")

    # ---- 保存 ----
    np.save(str(OUT_DIR / "fisheye_K.npy"), K_f)
    np.save(str(OUT_DIR / "fisheye_D.npy"), D_f)
    with open(OUT_DIR / "intrinsics.txt", "w") as f:
        f.write(f"# R1 全景相机 (img stream 5001) 鱼眼内参, 图像 {w}x{h}\n")
        f.write(f"model: fisheye (Kannala-Brandt)\n")
        f.write(f"rms: {rms_f:.4f} px ({n} images)\n")
        f.write(f"K:\n{np.array2string(K_f, precision=8, suppress_small=True)}\n")
        f.write(f"D:\n{np.array2string(D_f.ravel(), precision=8, suppress_small=True)}\n")
    print(f"\n已保存: {OUT_DIR}/fisheye_K.npy, fisheye_D.npy, intrinsics.txt")
    print("下一步: python3 capture_handeye_poses.py（需先按 README 打印 ArUco 标记）")


if __name__ == "__main__":
    main()
