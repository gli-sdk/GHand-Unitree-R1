#!/usr/bin/env python3
"""采集手眼标定位姿对（R1 眼在手外：头部相机看 ArUco 标记 + 真机机械臂位姿）。

用法:  python3 capture_handeye_poses.py [--side right] [--marker-len 0.08]

前置条件:
  1) 已完成内参标定（calib/fisheye_K.npy、fisheye_D.npy 存在）
  2) 打印 ArUco 标记（默认 DICT_6X6_250 id=0，边长 8cm）贴硬板，再刚性固定到
     夹爪/腕上（求解假设 gripper2marker 恒定，标记必须随夹爪一起动，不能手拿）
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
  标记随夹爪一起动，摆位姿时让它朝向相机、距镜头 0.05~0.8m 可被检出；
  每摆好一个位姿 → 按 SPACE 记录一帧（机械臂位姿 + 标记位姿 + 图像快照）。
  加 --auto 自动挑选：夹爪停稳（--steady-window 窗内 ≥--steady-frames 帧相邻
  平移<--steady-tra 且旋转<--steady-rot，窗口容错防单帧毛刺）→ 标记距离
  0.05~0.8m/重投影/头腰参考位合格即自动记录；同一位置重复自动剔除
  （与上一记录位姿 平移<5mm 且旋转<2° 跳过，--min-shift-tra/--min-shift-rot
  可调、设 0 关闭），采满 N 组自动退出；等待原因实时打印到终端（[auto] 等待: ...）。
  建议 20 组以上；平移跨度 ≥10cm、旋转跨度 ≥30°；位姿要覆盖后续实际作业区域。
  Q = 退出。记录文件: poses_handeye.jsonl
"""
import argparse
import json
import time
from collections import deque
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

# 自动模式（--auto）门限
STEADY_FRAMES = 3         # 静止判定: 滑动窗内达标帧对数下限（容错毛刺，防拖拽中误拍）
STEADY_WINDOW = 6         # 静止判定: 滑动窗大小(相邻帧对数)
STEADY_TRA_M = 0.008      # 静止判定: 相邻帧夹爪平移阈值(m)
STEADY_ROT_DEG = 3.0      # 静止判定: 相邻帧夹爪旋转阈值(deg)
MIN_SHIFT_TRA_M = 0.005   # 同一位置重复剔除: 与上一已记录位姿的最小平移(m)（--min-shift-tra 调，0=关闭）
MIN_SHIFT_ROT_DEG = 2.0   # 同一位置重复剔除: 与上一已记录位姿的最小旋转(deg)（--min-shift-rot 调，0=关闭）
MARKER_D_MIN, MARKER_D_MAX = 0.05, 0.8   # 标记离镜头距离范围(m)
MIN_SAVE_INTERVAL = 1.5   # 自动模式: 两次记录的最小间隔(秒)


def auto_record_ok(steady_cnt, steady_win, since_save, d_last_tra, d_last_rot,
                   marker_ok, reproj_ok, dist_ok, head_ok,
                   min_interval=MIN_SAVE_INTERVAL,
                   min_shift_tra=MIN_SHIFT_TRA_M, min_shift_rot=MIN_SHIFT_ROT_DEG,
                   steady_frames=STEADY_FRAMES,
                   marker_d_min=MARKER_D_MIN, marker_d_max=MARKER_D_MAX):
    """自动模式: 当前帧是否值得记录 → (go, 未满足原因列表)。纯函数，便于测试。
    steady_cnt/steady_win: 滑动窗内达标帧对数/窗口大小（窗内个别毛刺帧不清零）。"""
    why = []
    if steady_cnt < steady_frames:
        why.append(f"未停稳{steady_cnt}/{steady_frames}(窗{steady_win})")
    if since_save < min_interval:
        why.append("间隔中")
    if (min_shift_tra > 0 or min_shift_rot > 0) and \
            d_last_tra < min_shift_tra and d_last_rot < min_shift_rot:
        why.append("同一位置重复")
    if not marker_ok:
        why.append("未检出标记")
    elif not reproj_ok:
        why.append("重投影超限")
    elif not dist_ok:
        why.append(f"距离超{marker_d_min}~{marker_d_max}m")
    if not head_ok:
        why.append("头/腰偏离参考位")
    return (not why, why)


def main():
    ap = argparse.ArgumentParser(description="采集 R1 手眼标定位姿对")
    ap.add_argument("--side", default="right", choices=["left", "right"])
    ap.add_argument("--marker-len", type=float, default=0.08, help="ArUco 标记边长(米)")
    ap.add_argument("--aruco", default="6X6_250")
    ap.add_argument("--id", type=int, default=0)
    ap.add_argument("--out", type=Path, default=POSES_FILE)
    ap.add_argument("--calib-dir", type=Path, default=CALIB_DIR)
    ap.add_argument("--max-reproj", type=float, default=4.0,
                    help="ArUco 重投影误差上限(px)，超过拒绝记录")
    ap.add_argument("--marker-d-min", type=float, default=MARKER_D_MIN,
                    help="自动模式标记离镜头的最小距离(米)")
    ap.add_argument("--marker-d-max", type=float, default=MARKER_D_MAX,
                    help="自动模式标记离镜头的最大距离(米)")
    ap.add_argument("--auto", action="store_true",
                    help="自动挑选位姿（静止+与上一位姿差异+标记质量全合格自动记录）")
    ap.add_argument("--max-samples", type=int, default=70,
                    help="自动模式记录上限（本侧），达到后自动退出")
    ap.add_argument("--min-interval", type=float, default=MIN_SAVE_INTERVAL,
                    help="自动模式两次记录的最小间隔(秒)")
    ap.add_argument("--min-shift-tra", type=float, default=MIN_SHIFT_TRA_M,
                    help="自动模式与上一已记录位姿的最小平移(米)，0=关闭重复剔除")
    ap.add_argument("--min-shift-rot", type=float, default=MIN_SHIFT_ROT_DEG,
                    help="自动模式与上一已记录位姿的最小旋转(deg)，0=关闭重复剔除")
    ap.add_argument("--steady-frames", type=int, default=STEADY_FRAMES,
                    help="自动模式静止判定: 滑动窗内达标帧对数下限")
    ap.add_argument("--steady-window", type=int, default=STEADY_WINDOW,
                    help="自动模式静止判定: 滑动窗大小(相邻帧对数)")
    ap.add_argument("--steady-tra", type=float, default=STEADY_TRA_M,
                    help="自动模式静止判定: 相邻帧夹爪平移阈值(米)")
    ap.add_argument("--steady-rot", type=float, default=STEADY_ROT_DEG,
                    help="自动模式静止判定: 相邻帧夹爪旋转阈值(deg)")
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
    n_max = max((e.get("n", 0) for e in entries), default=0)  # 编号用最大 n+1，避免删除记录后新图片覆盖已有图片

    reader = StreamReader(5001)
    cv2.namedWindow("capture handeye", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("capture handeye", 960, 540)

    print("=" * 60)
    print(f"side={args.side}  ArUco={args.aruco} id={args.id}  边长={args.marker_len}m")
    print(f"已有 {n} 组记录。SPACE=记录  Q=退出")
    print("要求: 头部+腰部保持参考位（优先读 calib/head_ref.json，否则自动锁定；R 重锁并保存）、"
          f"标记（刚性固定在夹爪上）离镜头 {args.marker_d_min}~{args.marker_d_max}m")
    if args.auto:
        shift_txt = (f"与上一位姿平移≥{args.min_shift_tra * 1000:.0f}mm "
                     f"或旋转≥{args.min_shift_rot:.0f}° + "
                     if (args.min_shift_tra > 0 or args.min_shift_rot > 0) else
                     "位姿间距不限制 + ")
        print(f"AUTO 自动挑选: 夹爪停稳({args.steady_window}窗内≥{args.steady_frames}帧 "
              f"平移<{args.steady_tra * 1000:.0f}mm 且旋转<{args.steady_rot:.0f}°) + "
              f"{shift_txt}"
              f"标记距离 {args.marker_d_min}~{args.marker_d_max}m/重投影/参考位合格，"
              f"采满 {args.max_samples} 组自动退出")
    print("=" * 60)

    last_T = None
    for _e in reversed(entries):          # 续采: 以最近一次同侧记录为去重/提示基准
        if _e.get("side") == args.side:
            last_T = fk_torso(_e["side"], _e["q"])
            break
    n_side = sum(1 for e in entries if e.get("side") == args.side)  # 本侧已有记录数
    head_ref = None   # 标定参考位 (pitch, yaw, waist)，首次读到关节状态时锁定，R 键重锁
    last_st = None    # 最近一次有效关节状态（供 R 键重锁参考位）
    steady_hist = deque(maxlen=args.steady_window)  # 自动模式: 最近相邻帧对(dtra,drot)
    prev_T = None     # 自动模式: 上一帧夹爪 FK（判静止）
    last_save_t = 0.0 # 自动模式: 上一次记录时刻（防连拍）
    last_auto_why = None       # 自动模式: 上次打印的等待原因（终端诊断）
    last_why_print_t = 0.0     # 自动模式: 上次打印等待原因的时刻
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
            auto_go = False     # 自动模式: 本帧是否值得自动记录
            auto_why = []       # 自动模式: 未满足原因（画面显示「等待: ...」）
            T_cur = None        # 自动模式: 本帧夹爪 FK（记录分支复用）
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
                            # projectPoints 要求 (N,1,3) 三通道物点（(N,3) 会触发断言失败）
                            ax, _ = cv2.fisheye.projectPoints(
                                axis_pts.reshape(-1, 1, 3), rv, t, K, D)
                            ax = ax.reshape(-1, 2).astype(int)
                            for p, col in zip(ax[1:], [(0, 0, 255), (0, 255, 0), (255, 0, 0)]):
                                cv2.line(disp, tuple(ax[0]), tuple(p), col, 3)
                            # 重投影误差（质量过滤，超限拒绝记录）
                            proj, _ = cv2.fisheye.projectPoints(
                                obj_pts.reshape(-1, 1, 3), rv, t, K, D)
                            reproj_px = float(np.sqrt(np.mean(
                                np.sum((proj.reshape(-1, 2) - pts) ** 2, axis=1))))
                            cv2.putText(disp, f"id={mid} d={np.linalg.norm(t):.2f}m "
                                        f"reproj={reproj_px:.2f}px",
                                        (20, 80), cv2.FONT_HERSHEY_SIMPLEX,
                                        0.9, (0, 255, 0), 2)
                st = read_arm_state()
                if st is None:
                    steady_hist.clear()   # 自动模式: 关节状态断了 → 静止窗清零
                    prev_T = None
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
                    if args.auto:
                        q_cur = {j: float(st[j]) for j in ARM_CHAINS[args.side]}
                        T_cur = fk_torso(args.side, q_cur)
                        if prev_T is not None:
                            dtra = float(np.linalg.norm(T_cur[:3, 3] - prev_T[:3, 3]))
                            drot = rot_angle_deg(T_cur[:3, :3], prev_T[:3, :3])
                            steady_hist.append((dtra, drot))
                        prev_T = T_cur
                        steady_good = sum(1 for a, r in steady_hist
                                          if a < args.steady_tra and r < args.steady_rot)
                        if last_T is None:
                            d_last_tra, d_last_rot = 1e9, 1e9
                        else:
                            d_last_tra = float(np.linalg.norm(T_cur[:3, 3] - last_T[:3, 3]))
                            d_last_rot = rot_angle_deg(T_cur[:3, :3], last_T[:3, :3])
                        dist = None if T_c2m is None else float(np.linalg.norm(T_c2m[:3, 3]))
                        auto_go, auto_why = auto_record_ok(
                            steady_good, args.steady_window,
                            time.monotonic() - last_save_t,
                            d_last_tra, d_last_rot,
                            marker_ok=(T_c2m is not None),
                            reproj_ok=(reproj_px is not None and reproj_px <= args.max_reproj),
                            dist_ok=(dist is not None
                                     and args.marker_d_min <= dist <= args.marker_d_max),
                            head_ok=(not head_bad), min_interval=args.min_interval,
                            min_shift_tra=args.min_shift_tra, min_shift_rot=args.min_shift_rot,
                            steady_frames=args.steady_frames,
                            marker_d_min=args.marker_d_min, marker_d_max=args.marker_d_max)
                        if auto_go:
                            cv2.putText(disp, "AUTO SAVING...", (20, 210),
                                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
                        elif auto_why:
                            cv2.putText(disp, "等待: " + "/".join(auto_why), (20, 210),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
                        if auto_why:    # 终端诊断: 原因变化时打印（≤1 次/秒）
                            _t = time.monotonic()
                            if auto_why != last_auto_why and _t - last_why_print_t >= 1.0:
                                print(f"[auto] 等待: {'/'.join(auto_why)}")
                                last_auto_why = list(auto_why)
                                last_why_print_t = _t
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
            if key == ord(" ") or auto_go:
                manual = (not auto_go)          # SPACE 手动记录；auto_go 为自动触发
                if T_c2m is None:
                    if manual:
                        print("未检出目标 ArUco 标记，未记录。")
                    continue
                if reproj_px is None or reproj_px > args.max_reproj:
                    if manual:
                        print(f"ArUco 重投影误差过大（{reproj_px:.2f}px > "
                              f"{args.max_reproj:.2f}px），已跳过。")
                    continue
                if manual:
                    st_rec = read_arm_state()   # 手动: 以按键时刻的最新状态为准
                    if st_rec is None:
                        print("无机械臂状态（shm 未就绪），未记录。")
                        continue
                    if head_ref is None:
                        head_ref = (float(st_rec["head_pitch_joint"]),
                                    float(st_rec["head_yaw_joint"]),
                                    float(st_rec["waist_yaw_joint"]))
                    if head_bad:
                        print("警告: 头/腰偏离参考位，该记录在 solve 阶段会被排除，"
                              "建议回到参考位后重录（或按 R 重新锁定）。")
                    T_t2g = fk_torso(args.side, {j: float(st_rec[j])
                                                 for j in ARM_CHAINS[args.side]})
                else:
                    st_rec = st                 # 自动: 直接用本帧状态（静止门限已保证稳定）
                    T_t2g = T_cur
                q = {j: float(st_rec[j]) for j in ARM_CHAINS[args.side]}
                img_name = f"pose_{n_max + 1:03d}.jpg"
                cv2.imwrite(str(imgs_dir / img_name), frame)
                entry = {
                    "n": n_max + 1,
                    "ts": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "side": args.side,
                    "img": img_name,
                    "q": q,
                    "head_pitch": float(st_rec["head_pitch_joint"]),
                    "head_yaw": float(st_rec["head_yaw_joint"]),
                    "head_pitch_ref": float(head_ref[0]),
                    "head_yaw_ref": float(head_ref[1]),
                    "waist_yaw_ref": float(head_ref[2]),
                    "waist_yaw": float(st_rec["waist_yaw_joint"]),
                    "rvec": T_c2m[:3, :3].tolist(),  # 存旋转矩阵，避免 Rodrigues 歧义
                    "tvec": T_c2m[:3, 3].tolist(),
                    "reproj_px": reproj_px,
                    "marker_len": args.marker_len,
                }
                with open(out_file, "a") as f:
                    f.write(json.dumps(entry) + "\n")
                n += 1
                n_max += 1
                n_side += 1
                last_save_t = time.monotonic()
                gx = T_t2g[:3, 3]
                tag = "自动" if auto_go else ""
                print(f"[{n}] 已{tag}记录 {img_name}  夹爪 xyz=({gx[0]:.3f},{gx[1]:.3f},{gx[2]:.3f})m"
                      f"  标记 d={np.linalg.norm(T_c2m[:3, 3]):.2f}m"
                      + ("  <-- 头/腰偏离参考位!" if head_bad else ""))
                if last_T is not None:
                    dt = float(np.linalg.norm(T_t2g[:3, 3] - last_T[:3, 3]))
                    dr = rot_angle_deg(T_t2g[:3, :3], last_T[:3, :3])
                    if dt < args.min_shift_tra and dr < args.min_shift_rot:
                        print(f"    提示: 与上一位姿重复（平移<{args.min_shift_tra * 1000:.0f}mm "
                              f"且旋转<{args.min_shift_rot:.0f}°），请移动后再录。")
                last_T = T_t2g
                if args.auto and n_side >= args.max_samples:
                    print(f"已自动采集 {n_side} 组（≥{args.max_samples}），自动退出。")
                    break
    finally:
        reader.close()
        cv2.destroyAllWindows()

    print("-" * 60)
    print(f"共 {n} 组。下一步: python3 calibrate_handeye.py --side {args.side}")
    if n < 10:
        print("建议 20 组以上，覆盖作业空间 + 大姿态变化。")


if __name__ == "__main__":
    main()
