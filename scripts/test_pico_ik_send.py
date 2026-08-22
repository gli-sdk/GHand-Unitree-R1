#!/usr/bin/env python3


from __future__ import annotations

import argparse
import json
import math
import mmap
import os
import select
import struct
import sys
import time
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config
CONFIG = load_config()

import numpy as np

try:
    from r1_a5_ik_official import PicoR1DualArmIK
    _HAS_IK = True
except Exception as e:
    _HAS_IK = False
    print(f"[test] 无法导入 IK 求解器: {e}")
    print("[test] 请确认已安装 casadi/numpy，且在 R1Ghand/scripts 下运行")

PICO_STATE_FILE = CONFIG.paths.pico.state_file
SHM_CMD_NAME = CONFIG.hardware.shm.cmd_name
SHM_STATE_NAME = CONFIG.hardware.shm.state_name
JOINT_NAMES = tuple(CONFIG.hardware.shm.joint_idx.keys())
ARM10 = JOINT_NAMES[:10]
LEFT_IDX = [0, 1, 2, 3, 4]
RIGHT_IDX = [5, 6, 7, 8, 9]

DATA_TIMEOUT = 0.5


def read_pico_state() -> dict | None:

    try:
        if not PICO_STATE_FILE.is_file():
            return None
        state = json.loads(PICO_STATE_FILE.read_text(encoding="utf-8"))
        ts = state.get("timestamp", 0)
        if time.time() - ts > DATA_TIMEOUT:
            return None
        return state
    except Exception:
        return None


_cmd_fd: int | None = None
_cmd_mm: mmap.mmap | None = None
_state_fd: int | None = None
_state_mm: mmap.mmap | None = None
_shm_counter = 0


def init_shm() -> None:
    global _cmd_fd, _cmd_mm, _state_fd, _state_mm
    try:
        _cmd_fd = os.open("/dev/shm" + SHM_CMD_NAME, os.O_RDWR | os.O_CREAT, 0o666)
        os.ftruncate(_cmd_fd, 64)
        _cmd_mm = mmap.mmap(_cmd_fd, 64, mmap.MAP_SHARED,
                            mmap.PROT_READ | mmap.PROT_WRITE)

        _state_fd = os.open("/dev/shm" + SHM_STATE_NAME, os.O_RDWR | os.O_CREAT, 0o666)
        os.ftruncate(_state_fd, 52)
        _state_mm = mmap.mmap(_state_fd, 52, mmap.MAP_SHARED, mmap.PROT_READ)
    except Exception as e:
        print(f"[shm] init failed: {e}")


def read_feedback() -> list[float] | None:

    global _state_mm
    if _state_mm is None:
        return None
    try:
        _state_mm.seek(0)
        return list(struct.unpack("f" * 13, _state_mm.read(52)))
    except Exception as e:
        print(f"[shm] read feedback failed: {e}")
        return None


def write_targets(targets13: list[float], mode: int = 1) -> bool:

    global _shm_counter, _cmd_mm
    if _cmd_mm is None:
        return False
    _shm_counter += 1
    _cmd_mm.seek(0)
    _cmd_mm.write(struct.pack("ii" + "f" * 13, mode, _shm_counter, *targets13))
    return True


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def fmt_deg(rad):
    return f"{math.degrees(rad):+7.1f}°"


def side_active(pico, side: str) -> bool:
    c = pico.get(side, {})
    return bool(c.get("tracking_valid") and c.get("active"))


def compute_target(solver, pico: dict, current: list[float],
                   waist_yaw: float, period: float):

    current_q10 = current[:10]
    result = solver.update(current_q10, pico)

    target = list(current)
    left_on = side_active(pico, "left")
    right_on = side_active(pico, "right")


    right_ctrl = pico.get("right", {})
    a_btn = bool(right_ctrl.get("a_button", False))
    b_btn = bool(right_ctrl.get("b_button", False))
    waist_vel = 0.0
    if a_btn and not b_btn:
        waist_vel = 1.0
    elif b_btn and not a_btn:
        waist_vel = -1.0
    if waist_vel != 0.0:
        waist_yaw = clamp(waist_yaw + waist_vel * 1.0 * period, -1.92, 1.92)
        target[12] = waist_yaw

    if left_on and result.get("left") is not None:
        for i, idx in enumerate(LEFT_IDX):
            target[idx] = result["left"][i]
    if right_on and result.get("right") is not None:
        for i, idx in enumerate(RIGHT_IDX):
            target[idx] = result["right"][i]

    return target, waist_yaw


def ee_pos(solver, q10, side: str):

    try:
        mat = solver._ik.get_ee_pose(np.array(q10, dtype=float), side)
        return np.asarray(mat)[:3, 3].copy()
    except Exception:
        return None


def _stdin_enter_pressed() -> bool:

    try:
        r, _, _ = select.select([sys.stdin], [], [], 0)
        if r:
            sys.stdin.readline()
            return True
    except Exception:
        pass
    return False


def live_mode(args) -> None:
    init_shm()
    print("[test] 初始化 IK 求解器（CasADi+IPOPT，首次可能需几秒）...")
    solver = PicoR1DualArmIK()
    print(f"[test] 模式: {'实时发送到机器人' if args.send else '仅解算(不发送)'}")
    print("[test] 移动手柄观察数字变化，Ctrl+C 退出。\n")

    waist_yaw = 0.0
    waist_init = False
    last_status_print = 0.0
    last_ik_print = 0.0
    prev_fb = None

    try:
        while True:
            now = time.time()
            pico = read_pico_state()
            fb = read_feedback()
            current = fb if (fb is not None and len(fb) == 13) else [0.0] * 13
            if not waist_init:
                waist_yaw = current[12]
                waist_init = True

            if now - last_status_print >= 2.0:
                last_status_print = now
                if pico is None:
                    print("[status] 无手柄数据（桥未启动 / 手柄未追踪 / Send 未开）")
                else:
                    def sstr(s):
                        c = pico.get(s, {})
                        return ("追踪✓/激活●" if side_active(pico, s)
                                else ("追踪✓/锁定" if c.get("tracking_valid") else "追踪✗"))
                    print(f"[status] 左:{sstr('left')}  右:{sstr('right')}")

            if pico is None or not (side_active(pico, "left") or side_active(pico, "right")):
                time.sleep(args.period)
                continue

            target, waist_yaw = compute_target(solver, pico, current, waist_yaw, args.period)

            if now - last_ik_print >= 0.3:
                last_ik_print = now
                print(f"\n[{time.strftime('%H:%M:%S')}] 手柄: "
                      f"左={'激活' if side_active(pico,'left') else '锁定'} "
                      f"右={'激活' if side_active(pico,'right') else '锁定'}")
                for side, idxs, label in (("left", LEFT_IDX, "左臂"), ("right", RIGHT_IDX, "右臂")):
                    print(f"  {label}: " + "  ".join(
                        f"{JOINT_NAMES[j].split('_')[1][:4]} "
                        f"现{fmt_deg(current[j])}→目{fmt_deg(target[j])} "
                        f"(Δ{fmt_deg(target[j] - current[j])})"
                        for j in idxs))
                for side, label in (("left", "左"), ("right", "右")):
                    pe = ee_pos(solver, current[:10], side)
                    pt = ee_pos(solver, target[:10], side)
                    if pe is not None and pt is not None:
                        d = pt - pe
                        print(f"  {label}末端位移: dx={d[0]:+6.3f} dy={d[1]:+6.3f} "
                              f"dz={d[2]:+6.3f} m  |Δ|={np.linalg.norm(d):.3f} m")

            if args.send:
                if write_targets(target, mode=1):
                    if prev_fb is not None and fb is not None:
                        moved = max(abs(fb[i] - prev_fb[i]) for i in range(10))
                        if moved > 0.005:
                            print(f"  [send] 机器人反馈在动 (maxΔ={math.degrees(moved):.2f}°)")
                else:
                    print("  [send] 写 SHM 失败")
            else:
                if now - last_ik_print >= 0.3:
                    print("  (dry-run：未发送；加 --send 或 --record/--replay)")

            prev_fb = fb
            time.sleep(args.period)
    except KeyboardInterrupt:
        print("\n[test] 用户中断，退出。")


def record_mode(args) -> None:
    init_shm()
    print("[test] 初始化 IK 求解器...")
    solver = PicoR1DualArmIK()
    out = Path(args.record)
    print(f"[test] 录制到 {out}")
    print("[test] 做法：握把解锁 → 做「去」的动作 → 到顶点按【回车】结束（只录「去」）。\n")

    frames: list[dict] = []
    waist_yaw = 0.0
    waist_init = False
    last_print = 0.0
    started = False

    try:
        while True:
            now = time.time()
            pico = read_pico_state()
            fb = read_feedback()
            current = fb if (fb is not None and len(fb) == 13) else [0.0] * 13
            if not waist_init:
                waist_yaw = current[12]
                waist_init = True

            if _stdin_enter_pressed():
                break

            any_on = pico is not None and (side_active(pico, "left") or side_active(pico, "right"))
            if not any_on:
                if started:
                    print("[rec] 手柄已锁定/丢失，暂停录制（再次解锁继续）")
                    started = False
                time.sleep(args.period)
                continue

            if not started:
                started = True
                print("[rec] 开始录制（回车结束）...")

            target, waist_yaw = compute_target(solver, pico, current, waist_yaw, args.period)
            frames.append({"t": now, "q": target})

            if now - last_print >= 0.5:
                last_print = now
                d = ""
                if frames:
                    pe = ee_pos(solver, current[:10], "right")
                    pt = ee_pos(solver, target[:10], "right")
                    if pe is not None and pt is not None:
                        d = f" | 右末端位移 |Δ|={np.linalg.norm(pt-pe):.3f}m"
                print(f"[rec] 已录 {len(frames)} 帧{d}")

            time.sleep(args.period)
    except KeyboardInterrupt:
        print("\n[rec] 用户中断，保存已录内容。")

    if not frames:
        print("[rec] 没录到任何帧，不写文件。")
        return

    data = {"joint_names": JOINT_NAMES, "period": args.period,
            "frames": [{"q": f["q"]} for f in frames]}
    out.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
    print(f"[rec] 已保存 {len(frames)} 帧 → {out}")


def replay_mode(args) -> None:
    init_shm()
    path = Path(args.replay)
    if not path.is_file():
        print(f"[rep] 找不到文件: {path}")
        return
    data = json.loads(path.read_text(encoding="utf-8"))
    frames = data.get("frames", [])
    period = float(data.get("period", args.period))
    if not frames:
        print("[rep] 文件里没有帧。")
        return

    print(f"[rep] 载入 {len(frames)} 帧，周期 {period:.3f}s，开始发给机器人...")
    n = len(frames)
    for i, f in enumerate(frames):
        q = f["q"]
        write_targets(list(q), mode=1)
        if i == 0 or (i + 1) % 10 == 0 or i + 1 == n:
            fb = read_feedback()
            fbstr = ""
            if fb is not None and len(fb) == 13:
                fbstr = " 反馈右肘=" + fmt_deg(fb[8])
            print(f"[rep] {i+1}/{n} 帧 目标右肘={fmt_deg(q[8])}{fbstr}")
        time.sleep(period)

    print(f"[rep] 已发完末帧，机器人保持该位姿（桥持续保持最后目标）。")
    print("[rep] 结束。如需回原点，用 GUI 的「回原点」或手动关桥。")


def main() -> int:
    ap = argparse.ArgumentParser(description="Pico 手柄 IK 解算 / 录制 / 回放")
    ap.add_argument("--send", action="store_true", help="实时把解算结果发给机器人")
    ap.add_argument("--record", metavar="FILE", help="录制解算轨迹到文件（回车结束）")
    ap.add_argument("--replay", metavar="FILE", help="回放录制文件发给机器人，停在末帧")
    ap.add_argument("--once", action="store_true", help="（实时模式）只运行一次迭代")
    ap.add_argument("--period", type=float, default=0.033, help="循环/回放周期秒（默认 0.033）")
    args = ap.parse_args()

    if not _HAS_IK:
        print("[test] 无 IK 求解器，退出。")
        return 1

    if args.record:
        record_mode(args)
    elif args.replay:
        replay_mode(args)
    else:
        live_mode(args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

