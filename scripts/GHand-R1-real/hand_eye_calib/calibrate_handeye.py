#!/usr/bin/env python3
"""求解 R1 眼在手外（eye-to-hand）手眼标定：cam2base（相机→机器人基座）。

用法:  python3 calibrate_handeye.py [--side right] [--method park] [--poses poses_handeye.jsonl]

原理（已用合成数据验证 cv2 约定）:
  真值模型:  cam2marker_i = cam2base @ base2gripper_i @ gripper2marker(常量)
  等价于:    gripper2base_i @ base2cam @ cam2marker_i = gripper2marker(常量)
  （cv2 内部模型为 槽1·X·槽2 = 常量，X 在中间）
  喂给 cv2.calibrateHandEye(槽1←gripper2base, 槽2←cam2marker)，
  返回值 X = base2cam，故 cam2base = inv(X)。
  （合成数据验证: PARK/HORAUD/ANDREFF 恢复误差达机器精度）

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


def main():
    ap = argparse.ArgumentParser(description="R1 眼在手外标定求解")
    ap.add_argument("--side", default="right", choices=["left", "right"])
    ap.add_argument("--method", default="PARK", choices=METHODS,
                    help="推荐 PARK（稳健、精度高）；结果表会打印全部方法供对比")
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

    # 头/腰偏离参考位的记录排除（相机在头部，头部动则相机外参变，腰动则使用时要换算）；
    # 不同参考位的记录混用会破坏求解 → 按参考位分组，取记录数最多的一组
    groups, bad_head = {}, []
    for e in entries:
        if e["side"] != args.side:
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
        print(f"警告: 记录含 {len(groups)} 个不同参考位（头/腰），只采用最大组（{len(good)} 条），"
              f"其余 {dropped} 条已排除。")
    n = len(good)
    print(f"加载 {len(entries)} 条记录，side={args.side} 可用 {n} 条"
          + (f"（{len(bad_head)} 条因头/腰偏离参考位被排除）" if bad_head else ""))
    if n < 8:
        print("可用记录 < 8 条，标定结果不可靠。请补采位姿（建议 15+）。")

    Rs_g2b, ts_g2b, Rs_c2m, ts_c2m = [], [], [], []
    waist = []
    for e in good:
        T_b2g = fk_torso(e["side"], e["q"])
        T_g2b = inv_T(T_b2g)          # gripper2base（槽1）
        Rs_g2b.append(T_g2b[:3, :3])
        ts_g2b.append(T_g2b[:3, 3])
        T_c2m = T_from_Rt(np.array(e["rvec"]), np.array(e["tvec"]))  # cam2marker（槽2）
        Rs_c2m.append(T_c2m[:3, :3])
        ts_c2m.append(T_c2m[:3, 3])
        waist.append(e["waist_yaw"])

    def arr(Rs, ts):
        return (np.asarray(Rs, dtype=np.float64),
                np.asarray(ts, dtype=np.float64).reshape(-1, 3, 1))

    # ---- 多方法对比 ----
    print("\n各方法求得的 cam2base（相机→基座, 躯干系）:")
    print(f"{'method':<12}{'x(m)':>8}{'y(m)':>8}{'z(m)':>8}"
          f"{'yaw(deg)':>10}{'pitch':>8}{'roll':>8}")
    results = {}
    for m in METHODS:
        try:
            R_x, t_x = cv2.calibrateHandEye(*arr(Rs_g2b, ts_g2b),
                                            *arr(Rs_c2m, ts_c2m),
                                            method=getattr(cv2, f"CALIB_HAND_EYE_{m}"))
        except cv2.error as e:
            print(f"{m:<12} 求解失败: {e}")
            continue
        X = T_from_Rt(R_x, t_x.ravel())       # X = base2cam
        T_c2b = inv_T(X)                       # cam2base
        results[m] = T_c2b
        xyz, rpy = xyz_rpy(T_c2b)
        print(f"{m:<12}{xyz[0]:>8.3f}{xyz[1]:>8.3f}{xyz[2]:>8.3f}"
              f"{rpy[0]:>10.2f}{rpy[1]:>8.2f}{rpy[2]:>8.2f}")

    method = args.method.upper()
    if method not in results or not np.all(np.isfinite(results[method])):
        print(f"\n{method} 无有效解，改用 PARK。")
        method = "PARK"
    T_c2b = results[method]
    print(f"\n采用 {method} 的结果进行一致性检验与保存。")

    # ---- 逐对一致性: gripper2marker 应恒定 ----
    rot_errs, tra_errs, g2m = [], [], []
    for i in range(n):
        T_b2g = inv_T(T_from_Rt(Rs_g2b[i], ts_g2b[i]))   # 还原 base2gripper
        T_c2m = T_from_Rt(Rs_c2m[i], ts_c2m[i])          # cam2marker
        T_i = inv_T(T_c2b @ T_b2g) @ T_c2m               # gripper2marker_i
        g2m.append(T_i)
    R_mean = Rotation.from_matrix(np.array([T[:3, :3] for T in g2m])).mean().as_matrix()
    t_mean = np.mean([T[:3, 3] for T in g2m], axis=0)
    for T_i in g2m:
        rot_errs.append(rot_angle_deg(R_mean, T_i[:3, :3]))
        tra_errs.append(np.linalg.norm(T_i[:3, 3] - t_mean))
    print(f"gripper2marker 一致性: 旋转 mean={np.mean(rot_errs):.2f} deg "
          f"max={np.max(rot_errs):.2f} deg | 平移 mean={np.mean(tra_errs) * 1000:.1f} mm "
          f"max={np.max(tra_errs) * 1000:.1f} mm")

    # ---- 位姿多样性 ----
    Ps = np.array([inv_T(T_from_Rt(r, t))[:3, 3] for r, t in zip(Rs_g2b, ts_g2b)])
    d_max = max(np.linalg.norm(Ps[i] - Ps[j])
                for i in range(n) for j in range(i + 1, n)) if n > 1 else 0.0
    r_max = max(rot_angle_deg(Rs_g2b[i], Rs_g2b[j])
                for i in range(n) for j in range(i + 1, n)) if n > 1 else 0.0
    print(f"夹爪位姿跨度: 平移 {d_max:.2f} m, 旋转 {r_max:.1f} deg"
          + ("（建议 >0.1m / >30deg）" if d_max < 0.1 or r_max < 30 else ""))

    # ---- 腰部检查 ----
    w = np.array(waist)
    if np.ptp(w) > 0.02:
        print(f"警告: 记录期间 waist_yaw 变化 {np.ptp(w):.3f} rad —— 结果在躯干系内仍有效，"
              "但使用时必须左乘 T_waist(q_w) 换算到当前腰部系。")

    # ---- 保存 ----
    save_T(out_dir / "cam2base", T_c2b, "cam2base (相机系 -> 基座/躯干系, head=参考位 & waist=0)")
    print(f"\n已保存: {out_dir}/cam2base.npy, cam2base.txt")
    xyz, rpy = xyz_rpy(T_c2b)
    print(f"cam2base: xyz=({xyz[0]:.3f},{xyz[1]:.3f},{xyz[2]:.3f})m "
          f"rpy(deg)=({rpy[0]:.1f},{rpy[1]:.1f},{rpy[2]:.1f})")
    print("使用: T_base2obj = T_waist(q_w) @ cam2base @ T_cam2obj （头部保持标定参考位）")


if __name__ == "__main__":
    main()
