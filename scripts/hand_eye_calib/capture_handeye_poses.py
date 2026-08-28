#!/usr/bin/env python3
"""采集手眼标定位姿对（R1 眼在手外：头部相机看 ArUco 标记 + 真机机械臂位姿）。

用法:  python3 capture_handeye_poses.py [--side right] [--marker-len 0.08]

前置条件:
  1) 已完成内参标定（calib/fisheye_K.npy、fisheye_D.npy 存在）
  2) 打印 ArUco 标记（默认 DICT_6X6_250 id=0，边长 8cm）贴硬板
  3) 关掉 GUI 的「img全景」视频窗口（端口冲突），GUI 继续开着用于拖机械臂
  4) 保持手机 APP 预览页开启
  5) 把头部摆到想要的观察位、腰部摆到常用朝向并保持。相机装在头部，头部动则
     相机外参变，腰动则使用结果时要换算；参考位 = 头 pitch/yaw + 腰 yaw，存于
     calib/head_ref.json；若文件存在（GUI「R1手臂」页「记住当前位为参考位」
     按钮可生成）则优先读取，否则脚本启动后自动锁定当前头部/腰部位置为参考位；
     按 R 重新锁定并保存到该文件；偏离参考位 >0.03rad 会红字警告并标红记录。
  6) 采集期间腰部保持不动（腰动后使用结果需左乘腰部变换）

操作:
  用 GUI 拖机械臂，把夹爪/腕部摆到工作空间不同位置和姿态；
  手拿 ArUco 标记在镜头前 0.3~0.8m 处，让标记被检出；
  每摆好一个位姿 → 按 SPACE 记录一帧（机械臂位姿 + 标记位姿 + 图像快照）。
  建议 15 组以上；平移跨度 ≥10cm、旋转跨度 ≥30°；位姿要覆盖后续实际作业区域。
  Q = 退出。记录文件: poses_handeye.jsonl
"""
import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

from common import (ARM_CHAINS, HEAD_LIMIT_RAD, StreamReader, fk_torso, fisheye_pnp,
                    load_K_D, marker_obj_points, read_arm_state, rot_angle_deg)

BASE_DIR = Path(__file__).resolve().parent
POSES_FILE = BASE_DIR / "poses_handeye.jsonl"
IMGS_DIR = BASE_DIR / "poses_imgs"
CALIB_DIR = BASE_DIR / "calib"
HEAD_REF_FILE = CALIB_DIR / "head_ref.json"   # GUI「记住/回参考位」按钮与本脚本共用


def main():
    ap = argparse.ArgumentParser(description="采集 R1 手眼标定位姿对")
    ap.add_argument("--side", default="right", choices=["left", "right"])
    ap.add_argument("--marker-len", type=float, default=0.08, help="ArUco 标记边长(米)")
    ap.add_argument("--aruco", default="6X6_250")
    ap.add_argument("--id", type=int, default=0)
    ap.add_argument("--out", type=Path, default=POSES_FILE)
    ap.add_argument("--calib-dir", type=Path, default=CALIB_DIR)
    ap.add_argument("--max-reproj", type=float, default=1.5,
                    help="ArUco 重投影误差上限(px)，超过拒绝记录")
    args = ap.parse_args()

    K, D = load_K_D(args.calib_dir)
    try:
        aruco_dict = getattr(cv2.aruco, f"DICT_{args.aruco}")
    except AttributeError:
        print(f"未知 ArUco 字典 {args.aruco}，可用: DICT_4X4_50/5X5_100/6X6_250/7X7_250 等")
        return
    dictionary = cv2.aruco.Dictionary_get(aruco_dict)
    obj_pts = marker_obj_points(args.marker_len)
    axis_pts = np.array([[0, 0, 0], [args.marker_len, 0, 0],
                         [0, args.marker_len, 0], [0, 0, args.marker_len]], float)

    out_file = Path(args.out)
    imgs_dir = out_file.parent / "poses_imgs"
    imgs_dir.mkdir(parents=True, exist_ok=True)

    entries = []
    if out_file.exists():
        entries = [json.loads(l) for l in out_file.read_text().splitlines() if l.strip()]
    n = len(entries)

    reader = StreamReader(5001)
    cv2.namedWindow("capture handeye", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("capture handeye", 960, 540)

    print("=" * 60)
    print(f"side={args.side}  ArUco={args.aruco} id={args.id}  边长={args.marker_len}m")
    print(f"已有 {n} 组记录。SPACE=记录  Q=退出")
    print("要求: 头部+腰部保持参考位（优先读 calib/head_ref.json，否则自动锁定；R 重锁并保存）、"
          "标记离镜头 0.3~0.8m")
    print("=" * 60)

    last_T = None
    head_ref = None   # 标定参考位 (pitch, yaw, waist)，首次读到关节状态时锁定，R 键重锁
    last_st = None    # 最近一次有效关节状态（供 R 键重锁参考位）
    if HEAD_REF_FILE.exists():
        try:
            d = json.loads(HEAD_REF_FILE.read_text(encoding="utf-8"))
            w = float(d["waist_yaw"]) if "waist_yaw" in d else None
            head_ref = (float(d["head_pitch"]), float(d["head_yaw"]), w)
            w_txt = f" w={np.rad2deg(w):+.1f}" if w is not None else "（缺腰部，读到状态后补锁）"
            print(f"已载入 calib/head_ref.json 的标定参考位: "
                  f"p={np.rad2deg(head_ref[0]):+.1f} y={np.rad2deg(head_ref[1]):+.1f}{w_txt} deg")
        except (OSError, ValueError, KeyError) as e:
            print(f"读取 calib/head_ref.json 失败（{e}），改为启动后自动锁定。")

    def save_head_ref():
        """把当前参考位写入 calib/head_ref.json，供 GUI「回参考位（头+腰）」按钮使用。"""
        if head_ref is None or head_ref[2] is None:
            return   # 腰部还没锁定，不写半个参考位
        try:
            HEAD_REF_FILE.write_text(json.dumps(
                {"head_pitch": float(head_ref[0]), "head_yaw": float(head_ref[1]),
                 "waist_yaw": float(head_ref[2]),
                 "ts": time.strftime("%Y-%m-%d %H:%M:%S")},
                ensure_ascii=False, indent=2))
            print(f"标定参考位已保存到 calib/head_ref.json: "
                  f"p={np.rad2deg(head_ref[0]):+.1f} y={np.rad2deg(head_ref[1]):+.1f} "
                  f"w={np.rad2deg(head_ref[2]):+.1f} deg")
        except OSError as e:
            print(f"参考位文件写入失败: {e}")
    try:
        while True:
            frame = reader.read_frame()
            head_bad = False
            T_c2m = None
            reproj_px = None
            if frame is not None:
                disp = frame.copy()
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary)
                if ids is not None:
                    ids = ids.ravel()
                    cv2.putText(disp, "ids: " + str(ids.tolist()), (20, 40),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
                    for i, mid in enumerate(ids):
                        if mid == args.id:
                            pts = corners[i].reshape(4, 2)
                            R, t, ok = fisheye_pnp(obj_pts, pts, K, D)
                            T_c2m = np.vstack([np.hstack([R, t.reshape(3, 1)]),
                                               [0, 0, 0, 1]])
                            # 鱼眼投影画轴（drawFrameAxes 走针孔投影，鱼眼下不准）
                            rv = cv2.Rodrigues(R)[0]
                            ax, _ = cv2.fisheye.projectPoints(axis_pts, rv, t, K, D)
                            ax = ax.reshape(-1, 2).astype(int)
                            for p, col in zip(ax[1:], [(0, 0, 255), (0, 255, 0), (255, 0, 0)]):
                                cv2.line(disp, tuple(ax[0]), tuple(p), col, 3)
                            # 重投影误差（质量过滤，超限拒绝记录）
                            proj, _ = cv2.fisheye.projectPoints(obj_pts, rv, t, K, D)
                            reproj_px = float(np.sqrt(np.mean(
                                np.sum((proj.reshape(-1, 2) - pts) ** 2, axis=1))))
                            cv2.putText(disp, f"id={mid} d={np.linalg.norm(t):.2f}m "
                                        f"reproj={reproj_px:.2f}px",
                                        (20, 80), cv2.FONT_HERSHEY_SIMPLEX,
                                        0.9, (0, 255, 0), 2)
                st = read_arm_state()
                if st is None:
                    cv2.putText(disp, "NO ARM STATE - 桥未运行", (20, 120),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
                else:
                    last_st = st
                    hp, hy = st["head_pitch_joint"], st["head_yaw_joint"]
                    hw = st["waist_yaw_joint"]
                    if head_ref is None:
                        head_ref = (hp, hy, hw)   # 首次读到关节状态 → 锁定参考位
                        save_head_ref()
                    elif head_ref[2] is None:     # 旧参考位文件缺腰部 → 补锁并保存
                        head_ref = (head_ref[0], head_ref[1], hw)
                        save_head_ref()
                    hp_r, hy_r, hw_r = head_ref
                    head_bad = (abs(hp - hp_r) > HEAD_LIMIT_RAD
                                or abs(hy - hy_r) > HEAD_LIMIT_RAD
                                or abs(hw - hw_r) > HEAD_LIMIT_RAD)
                    msg = (f"head: p={np.rad2deg(hp):+.1f} y={np.rad2deg(hy):+.1f} "
                           f"w={np.rad2deg(hw):+.1f} deg "
                           + ("!!! 头/腰偏离参考位" if head_bad else "(OK)"))
                    cv2.putText(disp, msg, (20, 120), cv2.FONT_HERSHEY_SIMPLEX,
                                0.9, (0, 0, 255) if head_bad else (0, 255, 0), 2)
                    cv2.putText(disp, f"参考位: p={np.rad2deg(hp_r):+.1f} "
                                f"y={np.rad2deg(hy_r):+.1f} w={np.rad2deg(hw_r):+.1f} deg  (R=重锁)",
                                (20, 150), cv2.FONT_HERSHEY_SIMPLEX,
                                0.8, (255, 255, 0), 2)
                cv2.putText(disp, f"records: {n}", (20, 180),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
            else:
                disp = 255 * np.ones((720, 1280, 3), dtype="uint8")
                cv2.putText(disp, "NO FRAME - 检查 APP 预览页 / 端口", (200, 360),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 3)
            cv2.imshow("capture handeye", disp)
            key = cv2.waitKey(30) & 0xFF
            if key == ord("q"):
                break
            if key == ord("r"):
                if last_st is not None:
                    head_ref = (float(last_st["head_pitch_joint"]),
                                float(last_st["head_yaw_joint"]),
                                float(last_st["waist_yaw_joint"]))
                    print(f"已重新锁定标定参考位: p={np.rad2deg(head_ref[0]):+.1f} "
                          f"y={np.rad2deg(head_ref[1]):+.1f} w={np.rad2deg(head_ref[2]):+.1f} deg")
                    save_head_ref()
                else:
                    print("无机械臂状态，无法锁定参考位。")
            if key == ord(" "):
                if T_c2m is None:
                    print("未检出目标 ArUco 标记，未记录。")
                    continue
                if reproj_px is None or reproj_px > args.max_reproj:
                    print(f"ArUco 重投影误差过大（{reproj_px:.2f}px > "
                          f"{args.max_reproj:.2f}px），已跳过。")
                    continue
                st = read_arm_state()
                if st is None:
                    print("无机械臂状态（shm 未就绪），未记录。")
                    continue
                if head_ref is None:
                    head_ref = (float(st["head_pitch_joint"]),
                                float(st["head_yaw_joint"]),
                                float(st["waist_yaw_joint"]))
                if head_bad:
                    print("警告: 头/腰偏离参考位，该记录在 solve 阶段会被排除，"
                          "建议回到参考位后重录（或按 R 重新锁定）。")
                q = {j: float(st[j]) for j in ARM_CHAINS[args.side]}
                T_t2g = fk_torso(args.side, q)
                img_name = f"pose_{n + 1:03d}.jpg"
                cv2.imwrite(str(imgs_dir / img_name), frame)
                entry = {
                    "n": n + 1,
                    "ts": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "side": args.side,
                    "img": img_name,
                    "q": q,
                    "head_pitch": float(st["head_pitch_joint"]),
                    "head_yaw": float(st["head_yaw_joint"]),
                    "head_pitch_ref": float(head_ref[0]),
                    "head_yaw_ref": float(head_ref[1]),
                    "waist_yaw_ref": float(head_ref[2]),
                    "waist_yaw": float(st["waist_yaw_joint"]),
                    "rvec": T_c2m[:3, :3].tolist(),  # 存旋转矩阵，避免 Rodrigues 歧义
                    "tvec": T_c2m[:3, 3].tolist(),
                    "reproj_px": reproj_px,
                    "marker_len": args.marker_len,
                }
                with open(out_file, "a") as f:
                    f.write(json.dumps(entry) + "\n")
                n += 1
                gx = T_t2g[:3, 3]
                print(f"[{n}] 已记录 {img_name}  夹爪 xyz=({gx[0]:.3f},{gx[1]:.3f},{gx[2]:.3f})m"
                      f"  标记 d={np.linalg.norm(T_c2m[:3, 3]):.2f}m"
                      + ("  <-- 头/腰偏离参考位!" if head_bad else ""))
                if last_T is not None:
                    dt = float(np.linalg.norm(T_t2g[:3, 3] - last_T[:3, 3]))
                    dr = rot_angle_deg(T_t2g[:3, :3], last_T[:3, :3])
                    if dt < 0.05 and dr < 15.0:
                        print("    提示: 与上一位姿太接近，请平移≥5cm 或旋转≥15°再录。")
                last_T = T_t2g
    finally:
        reader.close()
        cv2.destroyAllWindows()

    print("-" * 60)
    print(f"共 {n} 组。下一步: python3 calibrate_handeye.py --side {args.side}")
    if n < 10:
        print("建议 15 组以上，覆盖作业空间 + 大姿态变化。")


if __name__ == "__main__":
    main()
