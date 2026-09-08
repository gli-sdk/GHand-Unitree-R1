#!/usr/bin/env python3
"""R1 眼在手外标定 —— 一体化子工程（博客五步流程的 R1 适配版）。

参考: 眼在手外_原版.py（D435i + ROS2 的原博客代码）
五大步与博客一一对应，R1 A5 上的差异:

  ① 初始化相机      D435i SDK 出厂内参        → 读本工程已标定的鱼眼 K/D + img 流(5001)
  ② 读取机器人 TF   ROS2 TF base→gripper      → 读 /dev/shm 关节反馈 + fk_torso 算 base2gripper
  ③ 检测 ArUco      estimatePoseSingleMarkers  → detectMarkers + fisheye_pnp（鱼眼，针孔会失真）
  ④ 采集多组数据    S 键记录 + 重投影过滤 + 位姿去重 → 同（另加头部参考位门控 + --auto 自动挑选）
  ⑤ 调用 OpenCV 标定  5 方法对比 + 综合评分选优  → 同

关于 cv2 约定（已用合成数据验证到机器精度）:
  cv2.calibrateHandEye(槽1←gripper2base, 槽2←cam2marker) 的返回值 X 就是
  cam2base（相机系→基座系），直接可用、无需取逆。内部模型为 槽1_i·X·槽2_i = 常量：
  由真值模型 cam2marker_i = base2cam @ base2gripper_i @ gripper2marker(常量) 代回，
  g2b_i @ cam2base @ cam2marker_i = gripper2marker 恒成立，中间项正是 cam2base。
  博客原代码把返回矩阵标注为 "camera→base" 是正确的，本脚本按 cam2base = X 输出。

用法:
  python3 eyetohand_r1.py [--side right] [--marker-len 0.08] [--n-samples 70]
                          [--auto] [--min-interval 1.5]
前置条件: 同主流程（内参已标定、关 GUI img 窗口、APP 预览页开启、头/腰停参考位）
--auto:   自动挑选（与主流程 capture_handeye_poses.py --auto 同款）—— 夹爪停稳
          （--steady-window 窗内 ≥--steady-frames 帧相邻平移<--steady-tra 且旋转
          <--steady-rot，窗口容错防单帧毛刺）→ 标记 0.05~0.8m/重投影/参考位
          合格即自动记录；同一位置重复自动剔除（与上一记录位姿 平移<5mm 且
          旋转<2° 跳过，--min-shift-tra/--min-shift-rot 可调、设 0 关闭），
          采满 --n-samples 组自动求解；等待原因打印到终端
输出:    calibration_data/calibration_<ts>.json（博客式完整数据包）
         calibration_data/cam2base.npy + cam2base.txt（相机系→基座系，直接用）
"""
import argparse
import json
import sys
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

BASE_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE_DIR.parent))  # 复用上一层 hand_eye_calib/common.py
from common import (ARM_CHAINS, HEAD_LIMIT_RAD, StreamReader, fk_torso, fisheye_pnp,
                    head_ref_of, inv_T, load_K_D, marker_obj_points, read_arm_state,
                    rot_angle_deg, save_T, T_from_Rt, xyz_rpy)

OUT_DIR = BASE_DIR / "calibration_data"
MAIN_CALIB_DIR = BASE_DIR.parent / "calib"
HEAD_REF_FILE = MAIN_CALIB_DIR / "head_ref.json"   # GUI「记住/回参考位」按钮与本脚本共用
ROT_ERROR_WEIGHT_M = 0.50  # 综合评分里姿态误差的折算权重（与博客一致）

METHODS = ["TSAI", "PARK", "HORAUD", "ANDREFF", "DANIILIDIS"]

# 自动模式（--auto）门限（与主流程 capture_handeye_poses.py 一致）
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


# --------------------------------------------------------------------------- #
# ⑤ 调用 OpenCV 标定（纯计算，便于测试；喂法与已验证约定一致）
# --------------------------------------------------------------------------- #

def solve_handeye(entries, side):
    """输入采集记录（主流程 poses_handeye.jsonl 同款 schema），返回
    {method: {"T_c2b": 4x4, "metrics": {...}}}。cam2base = cv2 返回的 X（无需取逆）。
    头/腰偏离各自参考位的记录被排除；多个参考位时取记录数最多的一组。"""
    groups = {}
    for e in entries:
        if e["side"] != side:
            continue
        rp, ry, rw = head_ref_of(e)
        waist_bad = (rw is not None and abs(e["waist_yaw"] - rw) > HEAD_LIMIT_RAD)
        if (abs(e["head_pitch"] - rp) > HEAD_LIMIT_RAD
                or abs(e["head_yaw"] - ry) > HEAD_LIMIT_RAD or waist_bad):
            continue
        groups.setdefault((round(rp, 4), round(ry, 4), round(rw, 4) if rw is not None else None),
                          []).append(e)
    good = max(groups.values(), key=len) if groups else []
    n = len(good)
    if n < 8:
        return None, n

    Rs_g2b, ts_g2b, Rs_c2m, ts_c2m = [], [], [], []
    for e in good:
        T_g2b = inv_T(fk_torso(side, e["q"]))          # gripper2base（槽1）
        Rs_g2b.append(T_g2b[:3, :3]); ts_g2b.append(T_g2b[:3, 3])
        T_c2m = T_from_Rt(np.array(e["rvec"]), np.array(e["tvec"]))  # cam2marker（槽2）
        Rs_c2m.append(T_c2m[:3, :3]); ts_c2m.append(T_c2m[:3, 3])
    Rs1 = np.asarray(Rs_g2b, dtype=np.float64)
    ts1 = np.asarray(ts_g2b, dtype=np.float64).reshape(-1, 3, 1)
    Rs2 = np.asarray(Rs_c2m, dtype=np.float64)
    ts2 = np.asarray(ts_c2m, dtype=np.float64).reshape(-1, 3, 1)

    results = {}
    for m in METHODS:
        try:
            R_x, t_x = cv2.calibrateHandEye(Rs1, ts1, Rs2, ts2,
                                            method=getattr(cv2, f"CALIB_HAND_EYE_{m}"))
        except cv2.error:
            continue
        T_c2b = T_from_Rt(R_x, t_x.ravel())            # X=cam2base（相机系→基座系）
        # 残差: gripper2marker_i = g2b_i @ X @ c2m_i 应恒定（X=cam2base 作中间项）
        X = T_from_Rt(R_x, t_x.ravel())
        g2m = [T_from_Rt(Rs_g2b[i], ts_g2b[i]) @ X @ T_from_Rt(Rs_c2m[i], ts_c2m[i])
               for i in range(n)]
        R_mean = Rotation.from_matrix(np.array([T[:3, :3] for T in g2m])).mean().as_matrix()
        t_mean = np.mean([T[:3, 3] for T in g2m], axis=0)
        rot_errs = [rot_angle_deg(R_mean, T[:3, :3]) for T in g2m]
        tra_errs = [np.linalg.norm(T[:3, 3] - t_mean) for T in g2m]
        metrics = {
            "mean_translation_error": float(np.mean(tra_errs)),
            "max_translation_error": float(np.max(tra_errs)),
            "mean_rotation_error_deg": float(np.mean(rot_errs)),
            "max_rotation_error_deg": float(np.max(rot_errs)),
            "per_sample_translation_error": [float(v) for v in tra_errs],
            "per_sample_rotation_error_deg": [float(v) for v in rot_errs],
            "combined_score": float(np.mean(tra_errs)
                                    + ROT_ERROR_WEIGHT_M * np.radians(np.mean(rot_errs))),
        }
        results[m] = {"T_c2b": T_c2b, "metrics": metrics}
    return results, n


# --------------------------------------------------------------------------- #
# ④ 采集多组数据（①~③ 融合在采集循环里）
# --------------------------------------------------------------------------- #

def main():
    ap = argparse.ArgumentParser(description="R1 眼在手外标定（博客式一体化子工程）")
    ap.add_argument("--side", default="right", choices=["left", "right"])
    ap.add_argument("--marker-len", type=float, default=0.08, help="ArUco 标记边长(米)")
    ap.add_argument("--aruco", default="6X6_250")
    ap.add_argument("--id", type=int, default=0)
    ap.add_argument("--n-samples", type=int, default=70, help="采满自动求解")
    ap.add_argument("--auto", action="store_true",
                    help="自动挑选位姿（静止+与上一位姿差异+标记质量全合格自动记录）")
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
    ap.add_argument("--max-reproj", type=float, default=4.0,
                    help="单帧 ArUco 重投影误差上限(px)，超过跳过（博客同款过滤）")
    ap.add_argument("--marker-d-min", type=float, default=MARKER_D_MIN,
                    help="自动模式标记离镜头的最小距离(米)")
    ap.add_argument("--marker-d-max", type=float, default=MARKER_D_MAX,
                    help="自动模式标记离镜头的最大距离(米)")
    ap.add_argument("--min-t", type=float, default=0.02, help="相邻位姿最小平移(m)去重")
    ap.add_argument("--min-rot", type=float, default=3.0, help="相邻位姿最小旋转(deg)去重")
    ap.add_argument("--calib-dir", type=Path, default=MAIN_CALIB_DIR,
                    help="鱼眼内参目录（默认主流程标好的 calib/）")
    args = ap.parse_args()

    # ① 初始化相机: 鱼眼内参 + 5001 流
    K, D = load_K_D(args.calib_dir)
    try:
        aruco_dict = getattr(cv2.aruco, f"DICT_{args.aruco}")
    except AttributeError:
        print(f"未知 ArUco 字典 {args.aruco}")
        return
    dictionary = cv2.aruco.Dictionary_get(aruco_dict)
    obj_pts = marker_obj_points(args.marker_len)
    axis_pts = np.array([[0, 0, 0], [args.marker_len, 0, 0],
                         [0, args.marker_len, 0], [0, 0, args.marker_len]], float)
    reader = StreamReader(5001)
    cv2.namedWindow("R1 handeye (blog flow)", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("R1 handeye (blog flow)", 960, 540)

    records, ts = [], time.strftime("%Y%m%d_%H%M%S")
    img_dir = OUT_DIR / "imgs" / ts    # 本组采集帧快照（与记录一一对应，可回溯）
    img_dir.mkdir(parents=True, exist_ok=True)
    head_ref = None    # 标定参考位 (pitch, yaw, waist)（首次读到关节状态时锁定，R 键重锁）
    last_st = None     # 最近一次有效关节状态（供 R 键重锁参考位）
    steady_hist = deque(maxlen=args.steady_window)  # 自动模式: 最近相邻帧对(dtra,drot)
    prev_T = None      # 自动模式: 上一帧夹爪 FK（判静止）
    last_save_t = 0.0  # 自动模式: 上一次记录时刻（防连拍）
    last_auto_why = None       # 自动模式: 上次打印的等待原因（终端诊断）
    last_why_print_t = 0.0     # 自动模式: 上次打印等待原因的时刻
    last_T = None      # 自动模式: 上一次已记录位姿的夹爪 FK（判与上一位姿差异）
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
    print("=" * 62)
    print(f"side={args.side}  ArUco={args.aruco} id={args.id}  边长={args.marker_len}m")
    print(f"SPACE=记录  Q=退出  R=重锁头部参考位  采满 {args.n_samples} 组自动求解")
    print("要求: 头部+腰部保持参考位(优先读 calib/head_ref.json，否则自动锁定；R 重锁并保存)、"
          f"标记刚性固定在夹爪上且离镜头 {args.marker_d_min}~{args.marker_d_max}m、"
          "SPACE 手动与已有位姿平移<2cm且旋转<3°去重")
    if args.auto:
        shift_txt = (f"与上一位姿平移≥{args.min_shift_tra * 1000:.0f}mm "
                     f"或旋转≥{args.min_shift_rot:.0f}° + "
                     if (args.min_shift_tra > 0 or args.min_shift_rot > 0) else
                     "位姿间距不限制 + ")
        print(f"AUTO 自动挑选: 夹爪停稳({args.steady_window}窗内≥{args.steady_frames}帧 "
              f"平移<{args.steady_tra * 1000:.0f}mm 且旋转<{args.steady_rot:.0f}°) + "
              f"{shift_txt}"
              f"标记距离 {args.marker_d_min}~{args.marker_d_max}m/重投影/参考位合格，"
              f"采满 {args.n_samples} 组自动求解")
    print("=" * 62)

    def record_sample(st_in=None):
        """按博客顺序读 TF→姿态过滤→存数据；返回是否新记录。
        st_in: 自动模式传入本帧已读关节状态（静止门限已保证稳定）；手动为 None 现读。"""
        nonlocal records, head_ref
        st = st_in if st_in is not None else read_arm_state()   # ② 读取机器人"TF"（R1: 关节反馈+FK）
        if st is None:
            print("无机械臂状态（shm 未就绪），未记录。")
            return False
        hp, hy = st["head_pitch_joint"], st["head_yaw_joint"]
        hw = st["waist_yaw_joint"]
        if head_ref is None:
            head_ref = (hp, hy, hw)
        elif head_ref[2] is None:     # 旧参考位文件缺腰部 → 补锁并保存
            head_ref = (head_ref[0], head_ref[1], hw)
            save_head_ref()
        head_bad = (abs(hp - head_ref[0]) > HEAD_LIMIT_RAD
                    or abs(hy - head_ref[1]) > HEAD_LIMIT_RAD
                    or abs(hw - head_ref[2]) > HEAD_LIMIT_RAD)
        if head_bad:
            print(f"警告: 头/腰偏离参考位(p={np.rad2deg(hp):+.1f} y={np.rad2deg(hy):+.1f} "
                  f"w={np.rad2deg(hw):+.1f} deg)，该记录求解时会被排除，"
                  "建议回到参考位后重录（或按 R 重新锁定）。")
        q = {j: float(st[j]) for j in ARM_CHAINS[args.side]}
        T_b2g = fk_torso(args.side, q)
        # 位姿去重（博客: 与所有已有位姿比，平移/旋转双阈值）。
        # 仅 SPACE 手动触发时去重；自动模式已由 auto_record_ok 把关（检测到+停稳即记录）
        if st_in is None:
            for e in records:
                T_old = fk_torso(args.side, e["q"])
                d = np.linalg.norm((inv_T(T_old) @ T_b2g)[:3, 3])
                r = rot_angle_deg(T_old[:3, :3], T_b2g[:3, :3])
                if d < args.min_t and r < args.min_rot:
                    print(f"与已有位姿太接近（位移 {d * 1000:.1f} mm, 旋转 {r:.2f}°），已跳过。")
                    return False
        entry = {
            "n": len(records) + 1,
            "ts": time.strftime("%Y-%m-%d %H:%M:%S"),
            "side": args.side,
            "img": f"blog_{len(records) + 1:03d}.jpg",
            "q": q,
            "head_pitch": float(hp), "head_yaw": float(hy),
            "head_pitch_ref": float(head_ref[0]), "head_yaw_ref": float(head_ref[1]),
            "waist_yaw_ref": float(head_ref[2]),
            "waist_yaw": float(st["waist_yaw_joint"]),
            "rvec": T_c2m_cur[:3, :3].tolist(),
            "tvec": T_c2m_cur[:3, 3].tolist(),
            "reproj_px": reproj_cur,
            "marker_len": args.marker_len,
        }
        records.append(entry)
        cv2.imwrite(str(img_dir / entry["img"]), frame)   # 帧快照，与记录一一对应
        g = T_b2g[:3, 3]
        print(f"[{len(records)}] 夹爪 xyz=({g[0]:.3f},{g[1]:.3f},{g[2]:.3f})m  "
              f"标记 d={np.linalg.norm(T_c2m_cur[:3, 3]):.2f}m  reproj={reproj_cur:.2f}px"
              + ("  <-- 头/腰偏离参考位!" if head_bad else ""))
        return True

    try:
        while True:
            frame = reader.read_frame()
            T_c2m_cur, reproj_cur, head_bad = None, None, False
            auto_go = False     # 自动模式: 本帧是否值得自动记录
            auto_why = []       # 自动模式: 未满足原因（画面显示「等待: ...」）
            if frame is not None:
                disp = frame.copy()
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary)
                if ids is not None:
                    for i, mid in enumerate(ids.ravel()):
                        if mid == args.id:
                            # ③ 检测 ArUco: 鱼眼 PnP（estimatePoseSingleMarkers 走针孔，不适用）
                            pts = corners[i].reshape(4, 2)
                            R, t, ok = fisheye_pnp(obj_pts, pts, K, D)
                            T_c2m_cur = np.vstack([np.hstack([R, t.reshape(3, 1)]),
                                                   [0, 0, 0, 1]])
                            rv = cv2.Rodrigues(R)[0]
                            # projectPoints 要求 (N,1,3) 三通道物点（(N,3) 会触发断言失败）
                            proj, _ = cv2.fisheye.projectPoints(
                                obj_pts.reshape(-1, 1, 3), rv, t, K, D)
                            reproj_cur = float(np.sqrt(np.mean(
                                np.sum((proj.reshape(-1, 2) - pts) ** 2, axis=1))))
                            ax, _ = cv2.fisheye.projectPoints(
                                axis_pts.reshape(-1, 1, 3), rv, t, K, D)
                            ax = ax.reshape(-1, 2).astype(int)
                            for p, col in zip(ax[1:], [(0, 0, 255), (0, 255, 0), (255, 0, 0)]):
                                cv2.line(disp, tuple(ax[0]), tuple(p), col, 3)
                            cv2.putText(disp, f"id={mid} d={np.linalg.norm(t):.2f}m "
                                        f"reproj={reproj_cur:.2f}px", (20, 80),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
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
                        dist = None if T_c2m_cur is None else float(
                            np.linalg.norm(T_c2m_cur[:3, 3]))
                        auto_go, auto_why = auto_record_ok(
                            steady_good, args.steady_window,
                            time.monotonic() - last_save_t,
                            d_last_tra, d_last_rot,
                            marker_ok=(T_c2m_cur is not None),
                            reproj_ok=(reproj_cur is not None
                                       and reproj_cur <= args.max_reproj),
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
                cv2.putText(disp, f"records: {len(records)}/{args.n_samples}",
                            (20, 180), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
            else:
                disp = 255 * np.ones((720, 1280, 3), dtype="uint8")
                cv2.putText(disp, "NO FRAME - 检查 APP 预览页 / 端口", (200, 360),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 3)
            cv2.imshow("R1 handeye (blog flow)", disp)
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
                if T_c2m_cur is None:
                    if manual:
                        print("未检出目标 ArUco 标记，未记录。")
                    continue
                if reproj_cur is None or reproj_cur > args.max_reproj:
                    if manual:
                        print(f"ArUco 重投影误差过大（{reproj_cur:.2f}px > "
                              f"{args.max_reproj:.2f}px），已跳过。")
                    continue
                if record_sample(st if auto_go else None):
                    last_save_t = time.monotonic()
                    last_T = fk_torso(args.side, records[-1]["q"])
                    if args.auto and len(records) >= args.n_samples:
                        print(f"已自动采集 {len(records)} 组（≥{args.n_samples}），开始求解。")
                        break
    finally:
        reader.close()
        cv2.destroyAllWindows()

    if len(records) < 8:
        print(f"仅 {len(records)} 组，不足以求解（≥8 组），退出。")
        return

    # ---- 求解 + 结果保存（⑤） ----
    results, n_good = solve_handeye(records, args.side)
    if not results:
        print("求解失败，退出。")
        return
    print(f"\n{len(records)} 组记录中可用 {n_good} 组（头/腰参考位一致），各方法一致性:")
    ranked = []
    for m, r in results.items():
        met = r["metrics"]
        print(f"  {m:<12} 平移 mean={met['mean_translation_error'] * 1000:.1f} mm "
              f"max={met['max_translation_error'] * 1000:.1f} mm | "
              f"旋转 mean={met['mean_rotation_error_deg']:.2f}° "
              f"max={met['max_rotation_error_deg']:.2f}° | "
              f"综合 {met['combined_score'] * 1000:.1f} mm")
        ranked.append((met["combined_score"], m))
    ranked.sort()
    best = ranked[0][1]
    T_c2b = results[best]["T_c2b"]
    met = results[best]["metrics"]
    print(f"\n=== 最优方法: {best} ===  cam2base（相机系 → 基座/躯干系）:")
    xyz, rpy = xyz_rpy(T_c2b)
    print(f"  xyz=({xyz[0]:.3f},{xyz[1]:.3f},{xyz[2]:.3f})m  "
          f"rpy(deg)=({rpy[0]:.1f},{rpy[1]:.1f},{rpy[2]:.1f})")
    print("  逐组残差:")
    for i, (te, re) in enumerate(zip(met["per_sample_translation_error"],
                                     met["per_sample_rotation_error_deg"]), start=1):
        print(f"    #{i:02d}: 位置 {te * 1000:.1f} mm, 姿态 {re:.2f}°")

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    # 博客式完整数据包
    package = {
        "timestamp": ts,
        "calibration_mode": "eye_to_hand_static_camera",
        "camera_params": {"model": "fisheye_kannala_brandt",
                          "K": K.tolist(), "D": D.tolist(),
                          "note": "由本工程 calibrate_intrinsics.py 标定（R1 全景 5001 流）"},
        "marker_params": {"dictionary": args.aruco, "id": args.id,
                          "marker_length": args.marker_len},
        "robot": {"side": args.side,
                  "note": "FK=躯干系(waist_yaw=0)，头/腰不参与；使用结果时头部/腰部须保持标定参考位"},
        "samples": records,
        "result": {
            "method": best,
            "cam2base": T_c2b.tolist(),
            "metrics": met,
            "note": "cam2base = cv2.calibrateHandEye 返回的 X（喂法 g2b,c2m 返回即"
                    "相机系→基座系，合成数据验证，无需取逆）。"
                    "变换相机系目标到基座系: T_base2obj = T_waist(q_w) @ cam2base @ T_cam2obj",
        },
    }
    pkg_file = OUT_DIR / f"calibration_{ts}.json"
    pkg_file.write_text(json.dumps(package, indent=2, ensure_ascii=False))
    save_T(OUT_DIR / "cam2base", T_c2b, "cam2base (相机系 -> 基座/躯干系, 头/腰=参考位 & waist=0)")
    print(f"\n已保存: {pkg_file}")
    print(f"已保存: {OUT_DIR}/cam2base.npy, cam2base.txt（可直接用于主流程）")


if __name__ == "__main__":
    main()
