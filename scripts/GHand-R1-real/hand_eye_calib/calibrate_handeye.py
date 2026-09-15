#!/usr/bin/env python3
"""求解 R1 眼在手外（eye-to-hand）手眼标定：cam2base（相机→机器人基座）。

用法:  python3 calibrate_handeye.py [--side right|left|both] [--method park] [--poses poses_handeye.jsonl]

原理（已用合成数据验证 cv2 约定）:
  真值模型:  cam2marker_i = base2cam @ base2gripper_i @ gripper2marker(常量)
             （cam2marker=物体系→相机系；base2cam = inv(cam2base)）
  等价于:    gripper2base_i @ cam2base @ cam2marker_i = gripper2marker(常量)
  （cv2 内部模型为 槽1·X·槽2 = 常量，X 在中间）
  喂给 cv2.calibrateHandEye(槽1←gripper2base, 槽2←cam2marker)，
  返回值 X = cam2base（相机系→基座系，直接可用，无需取逆）。
  （合成数据验证: 中等旋转下 5 方法均恢复真值到机器精度；大旋转(~π)下
    PARK/ANDREFF 仍精确，TSAI/HORAUD/DANIILIDIS 数值稳定性下降）

离群剔除:
  求解后逐条计算 gripper2marker 一致性误差（该量理论上恒定），
  迭代剔除误差最大的一条并重解，直到最大误差 < 门限（OUTLIER_TRA_MM/OUTLIER_ROT_DEG）
  或达到保底记录数（MIN_KEEP）。剔除的是标记检测噪声大的记录，不损失有效信息。

左右臂关系:
  相机在头部，cam2base 对左右臂是同一个物理量；左右臂只是两条独立测量链，
  各自的 gripper2marker 常量不同，因此必须分侧求解，不能把两侧记录直接合并喂给
  calibrateHandEye（常量不一致会破坏求解）。--side both: 两臂各自剔除求解后，
  旋转取流形均值、平移按保留记录数加权，融合保存；并打印两臂互差作为精度参考。

输出:
  calib/cam2base.npy  — 相机系→基座系（躯干系，waist_yaw=0、头/腰在标定参考位时）的 4x4
  calib/cam2base.txt  — 人可读版（xyz 米 + rpy 度）

使用（检测到目标 T_cam2obj 后）:
  T_base2obj = cam2base @ T_cam2obj
  若使用时腰部转角 q_w 非零:  T_base2obj = T_waist(q_w) @ cam2base @ T_cam2obj
  （T_waist = 绕 Z 轴旋转 waist_yaw，头部和腰部必须保持标定时的参考位；
    回参考位 = 头 pitch/yaw + 腰 yaw 一起恢复）
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from common import (ARM_CHAINS, HEAD_LIMIT_RAD, T_from_Rt, fk_torso, head_ref_of,
                    inv_T, rot_angle_deg, save_T, xyz_rpy)

BASE_DIR = Path(__file__).resolve().parent
POSES_FILE = BASE_DIR / "poses_handeye.jsonl"
OUT_DIR = BASE_DIR / "calib"

METHODS = ["TSAI", "PARK", "HORAUD", "ANDREFF", "DANIILIDIS"]

OUTLIER_TRA_MM = 15.0   # 离群门限: gripper2marker 平移一致性（mm）
OUTLIER_ROT_DEG = 3.0   # 离群门限: gripper2marker 旋转一致性（deg）
MIN_KEEP = 20           # 迭代剔除保底记录数，低于此数停止剔除


def select_good(entries, side):
    """按 side 过滤，排除头/腰偏离参考位的记录；按参考位分组，取最大组。"""
    groups, bad_head = {}, []
    for e in entries:
        if e["side"] != side:
            continue
        rp, ry, rw = head_ref_of(e)
        waist_bad = (rw is not None and abs(e["waist_yaw"] - rw) > HEAD_LIMIT_RAD)
        if (abs(e["head_pitch"] - rp) > HEAD_LIMIT_RAD
                or abs(e["head_yaw"] - ry) > HEAD_LIMIT_RAD or waist_bad):
            bad_head.append(e)
            continue
        groups.setdefault((round(rp, 4), round(ry, 4), round(rw, 4) if rw is not None else None),
                          []).append(e)
    good = max(groups.values(), key=len) if groups else []
    if len(groups) > 1:
        dropped = sum(len(v) for v in groups.values()) - len(good)
        print(f"警告: side={side} 记录含 {len(groups)} 个不同参考位（头/腰），"
              f"只采用最大组（{len(good)} 条），其余 {dropped} 条已排除。")
    return good, bad_head


def build_arrays(good):
    Rs_g2b, ts_g2b, Rs_c2m, ts_c2m = [], [], [], []
    for e in good:
        T_g2b = inv_T(fk_torso(e["side"], e["q"]))             # gripper2base（槽1）
        Rs_g2b.append(T_g2b[:3, :3])
        ts_g2b.append(T_g2b[:3, 3])
        T_c2m = T_from_Rt(np.array(e["rvec"]), np.array(e["tvec"]))  # cam2marker（槽2）
        Rs_c2m.append(T_c2m[:3, :3])
        ts_c2m.append(T_c2m[:3, 3])
    return (np.asarray(Rs_g2b, dtype=np.float64),
            np.asarray(ts_g2b, dtype=np.float64).reshape(-1, 3, 1),
            np.asarray(Rs_c2m, dtype=np.float64),
            np.asarray(ts_c2m, dtype=np.float64).reshape(-1, 3, 1))


def solve(arrays, method):
    Rs_g2b, ts_g2b, Rs_c2m, ts_c2m = arrays
    R_x, t_x = cv2.calibrateHandEye(Rs_g2b, ts_g2b, Rs_c2m, ts_c2m,
                                    method=getattr(cv2, f"CALIB_HAND_EYE_{method}"))
    return T_from_Rt(R_x, t_x.ravel())


def g2m_errors(T_c2b, arrays):
    """逐条 gripper2marker 一致性误差（该量应恒定，偏离者即离群）。"""
    Rs_g2b, ts_g2b, Rs_c2m, ts_c2m = arrays
    g2m = [T_from_Rt(Rs_g2b[i], ts_g2b[i].ravel()) @ T_c2b
           @ T_from_Rt(Rs_c2m[i], ts_c2m[i].ravel()) for i in range(len(Rs_g2b))]
    R_mean = Rotation.from_matrix(np.array([T[:3, :3] for T in g2m])).mean().as_matrix()
    t_mean = np.mean([T[:3, 3] for T in g2m], axis=0)
    rot_errs = [rot_angle_deg(R_mean, T[:3, :3]) for T in g2m]
    tra_errs = [float(np.linalg.norm(T[:3, 3] - t_mean)) for T in g2m]
    return rot_errs, tra_errs


def reject_outliers(good, method):
    """迭代剔除一致性最差的离群记录并重解，返回 (T, 保留记录, 被剔除列表)。"""
    idx = list(range(len(good)))
    dropped = []
    while True:
        arrays = build_arrays([good[i] for i in idx])
        T = solve(arrays, method)
        rot, tra = g2m_errors(T, arrays)
        worst = max(range(len(idx)),
                    key=lambda k: max(tra[k] / OUTLIER_TRA_MM, rot[k] / OUTLIER_ROT_DEG))
        if (tra[worst] <= OUTLIER_TRA_MM and rot[worst] <= OUTLIER_ROT_DEG) \
                or len(idx) <= MIN_KEEP:
            break
        dropped.append((good[idx[worst]], tra[worst], rot[worst]))
        idx.pop(worst)
    return T, [good[i] for i in idx], dropped


def side_stats(T_c2b, good, dropped, label):
    arrays = build_arrays(good)
    rot, tra = g2m_errors(T_c2b, arrays)
    print(f"{label} 离群剔除: {len(dropped)} 条（一致性>{OUTLIER_TRA_MM:.0f}mm "
          f"或>{OUTLIER_ROT_DEG:.0f}° 逐条剔除），保留 {len(good)} 条"
          + ("（已达保底数）" if len(good) <= MIN_KEEP and dropped else ""))
    for e, t, r in sorted(dropped, key=lambda x: -max(x[1], x[2]))[:5]:
        print(f"  剔除 n={e['n']} {e['img']}: tra={t * 1000:.1f}mm rot={r:.1f}°")
    print(f"{label} gripper2marker 一致性: 旋转 mean={np.mean(rot):.2f} "
          f"max={np.max(rot):.2f} deg | 平移 mean={np.mean(tra) * 1000:.1f} "
          f"max={np.max(tra) * 1000:.1f} mm")
    # 位姿多样性（保留集）
    Ps = np.array([fk_torso(e["side"], e["q"])[:3, 3] for e in good])
    Rs = np.array([inv_T(fk_torso(e["side"], e["q"]))[:3, :3] for e in good])
    d_max = max(np.linalg.norm(Ps[i] - Ps[j])
                for i in range(len(good)) for j in range(i + 1, len(good))) \
        if len(good) > 1 else 0.0
    r_max = max(rot_angle_deg(Rs[i], Rs[j])
                for i in range(len(good)) for j in range(i + 1, len(good))) \
        if len(good) > 1 else 0.0
    print(f"{label} 夹爪位姿跨度: 平移 {d_max:.2f} m, 旋转 {r_max:.1f} deg"
          + ("（建议 >0.1m / >30deg）" if d_max < 0.1 or r_max < 30 else ""))
    xyz, rpy = xyz_rpy(T_c2b)
    print(f"{label} cam2base: xyz=({xyz[0]:.3f},{xyz[1]:.3f},{xyz[2]:.3f})m "
          f"rpy(deg)=({rpy[0]:.1f},{rpy[1]:.1f},{rpy[2]:.1f})")
    return T_c2b, len(good)


def main():
    ap = argparse.ArgumentParser(description="R1 眼在手外标定求解（含离群剔除；--side both 融合双臂）")
    ap.add_argument("--side", default="right", choices=["left", "right", "both"])
    ap.add_argument("--method", default="PARK", choices=METHODS,
                    help="推荐 PARK（稳健、精度高）；单侧模式会打印全部方法供对比")
    ap.add_argument("--poses", type=Path, default=POSES_FILE)
    ap.add_argument("--out-dir", type=Path, default=OUT_DIR, help="cam2base 保存目录")
    args = ap.parse_args()
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    poses = Path(args.poses)
    if not poses.exists():
        print(f"未找到记录文件 {poses}。请先运行 capture_handeye_poses.py")
        return
    entries = [json.loads(l) for l in poses.read_text().splitlines() if l.strip()]
    print(f"记录文件共 {len(entries)} 条。")

    sides = ["left", "right"] if args.side == "both" else [args.side]
    finals = {}
    for side in sides:
        good, bad_head = select_good(entries, side)
        if not good:
            print(f"side={side}: 无可用记录。")
            continue
        print(f"\n===== side={side}: 可用 {len(good)} 条"
              + (f"（{len(bad_head)} 条因头/腰偏离参考位被排除）" if bad_head else "")
              + " =====")
        method = args.method.upper()
        if args.side != "both":
            print("各方法求得的 cam2base（相机→基座, 躯干系，剔除前）:")
            print(f"{'method':<12}{'x(m)':>8}{'y(m)':>8}{'z(m)':>8}"
                  f"{'yaw(deg)':>10}{'pitch':>8}{'roll':>8}")
            results = {}
            for m in METHODS:
                try:
                    results[m] = solve(build_arrays(good), m)
                    xyz, rpy = xyz_rpy(results[m])
                    print(f"{m:<12}{xyz[0]:>8.3f}{xyz[1]:>8.3f}{xyz[2]:>8.3f}"
                          f"{rpy[0]:>10.2f}{rpy[1]:>8.2f}{rpy[2]:>8.2f}")
                except cv2.error as e:
                    print(f"{m:<12} 求解失败: {e}")
            if method not in results or not np.all(np.isfinite(results[method])):
                print(f"\n{method} 无有效解，改用 PARK。")
                method = "PARK"
        # 腰部检查（剔除前数据整体）
        w = np.array([e["waist_yaw"] for e in good])
        if np.ptp(w) > 0.02:
            print(f"警告: 记录期间 waist_yaw 变化 {np.ptp(w):.3f} rad —— 结果在躯干系内仍有效，"
                  "但使用时必须左乘 T_waist(q_w) 换算到当前腰部系。")
        T, good_kept, dropped = reject_outliers(good, method)
        finals[side] = side_stats(T, good_kept, dropped, f"[{side}]")

    if not finals:
        return
    if args.side == "both" and len(finals) == 2:
        (TL, nL), (TR, nR) = finals["left"], finals["right"]
        d = (TR[:3, 3] - TL[:3, 3]) * 1000
        print(f"\n两臂互差: 平移 {np.linalg.norm(d):.1f} mm "
              f"(Δxyz=[{d[0]:.0f},{d[1]:.0f},{d[2]:.0f}] mm), "
              f"旋转 {rot_angle_deg(TR[:3, :3], TL[:3, :3]):.2f} deg")
        R_avg = Rotation.from_matrix(np.array([TL[:3, :3], TR[:3, :3]])).mean().as_matrix()
        t_avg = (nL * TL[:3, 3] + nR * TR[:3, 3]) / (nL + nR)
        T_avg = np.eye(4)
        T_avg[:3, :3] = R_avg
        T_avg[:3, 3] = t_avg
        save_T(out_dir / "cam2base", T_avg,
               "cam2base (相机系 -> 基座/躯干系, head=参考位 & waist=0, 双臂融合)")
        xyz, rpy = xyz_rpy(T_avg)
        print(f"\n已保存双臂融合 cam2base: {out_dir}/cam2base.npy, cam2base.txt")
        print(f"cam2base: xyz=({xyz[0]:.3f},{xyz[1]:.3f},{xyz[2]:.3f})m "
              f"rpy(deg)=({rpy[0]:.1f},{rpy[1]:.1f},{rpy[2]:.1f})")
    else:
        side = args.side if args.side in finals else list(finals)[0]
        T = finals[side][0]
        save_T(out_dir / "cam2base", T,
               "cam2base (相机系 -> 基座/躯干系, head=参考位 & waist=0)")
        xyz, rpy = xyz_rpy(T)
        print(f"\n已保存（{side} 剔除后）: {out_dir}/cam2base.npy, cam2base.txt")
        print(f"cam2base: xyz=({xyz[0]:.3f},{xyz[1]:.3f},{xyz[2]:.3f})m "
              f"rpy(deg)=({rpy[0]:.1f},{rpy[1]:.1f},{rpy[2]:.1f})")
    print("使用: T_base2obj = T_waist(q_w) @ cam2base @ T_cam2obj （头部保持标定参考位）")


if __name__ == "__main__":
    main()
