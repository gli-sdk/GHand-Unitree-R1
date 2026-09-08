#!/usr/bin/env python3
"""上电探针 —— 数据采集链路建链前的现场验证工具(只观察,零运动指令)。

用途: record_episode.py 上线前,在机器人侧带电跑本脚本,把只有真机才能
回答的字段问清:
  1. 双手从站身份 / 固件 / 序列号,hand_type 与左右安装位匹配
  2. 反馈帧实际出现的关节 id 集合 vs config(joint_base_to_ghand_id)
  3. 反馈频率(Hz)—— 经 record_episode 同款环读取路径
  4. 零位: 自然张开(零位)时各关节反馈角度应≈0°
  5. speed 单位判定: 引导缓慢弯屈手指,积分 |speed·dt|/|Δθ|
     ≈1 → speed 与角度同单位(rad/s);≈57 → deg/s;动不够则无法判定
  6. torque 幅度: 静止噪声 vs 按压指尖峰值(建阈值用)
  7. 触觉: 数据形状 + 按压是否更新
  8. 桥状态 SHM: 存在 / 新旧布局(新版才有 dq/tau)/ 是否在推进

⚠ 与 GUI 互斥: 探针与 GUI 都会开反馈环写端(record_ipc 单写者保护),
GUI 已运行时本脚本会直接退出 —— 跑探针请先关 GUI。
本脚本不发任何运动指令,可安全反复跑。

用法:
  python3 probe_feedback_fields.py [--adapter eth0] [--idle 4] [--wiggle 12]
  python3 probe_feedback_fields.py --selfcheck    # 仅环境检查,不碰硬件
"""
from __future__ import annotations

import argparse
import math
import struct
import sys
import time
from pathlib import Path

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

# 与 record_episode.py 保持一致的桥状态 SHM 布局
STATE_SHM_PATH = "/dev/shm/r1ghand_bridge_state"
STATE_OLD = struct.Struct("<13f")             # 旧桥 52B: 只有 q
STATE_FULL = struct.Struct("<13f13f13f4x2Q")  # 新桥 176B: q|dq|tau|t_ns|seq

VERDICTS: list[tuple[str, bool, str]] = []


def verdict(item: str, ok: bool, note: str = "") -> None:
    VERDICTS.append((item, ok, note))
    print(f"  [{'PASS' if ok else 'FAIL'}] {item}" + (f" — {note}" if note else ""))


def check_env() -> bool:
    try:
        import pysoem  # noqa: F401
    except ImportError as exc:
        print(f"[env] pysoem 不可用({exc});需在装了 ghand SDK 依赖的机器上跑")
        return False
    try:
        from config import load_config  # noqa: F401
    except Exception as exc:
        print(f"[env] config 加载失败: {exc}")
        return False
    return True


def ring_writer_conflict() -> bool:
    """返回 True = 已有 GUI/探针在写反馈环,应退出。"""
    import record_ipc as IPC
    for side in ("left", "right"):
        r = IPC.HandRingReader(side)
        if r.valid and IPC.pid_alive(r.writer_pid):
            print(f"[env] 反馈环 {side} 已有写者 pid={r.writer_pid}"
                  f"(GUI 或另一探针)。请先关掉它再跑探针,避免写端冲突。")
            return True
    return False


def _desc_tactile(d) -> str:
    """粗略描述触觉数据结构(数组形状 / dict 键)。"""
    if hasattr(d, "shape"):
        return f"ndarray{tuple(d.shape)}/{getattr(d, 'dtype', '')}"
    if isinstance(d, dict):
        keys = {k: (_desc_tactile(v) if isinstance(v, (dict, list)) else type(v).__name__)
                for k, v in list(d.items())[:6]}
        return f"dict{keys}"
    return type(d).__name__


def _tactile_max(d) -> float:
    """触觉数值最大值(用来判断按压前后有无变化)。"""
    try:
        if hasattr(d, "shape"):
            return float(np.nanmax(np.asarray(d, dtype=float))) if d.size else 0.0
        if isinstance(d, dict):
            return max((_tactile_max(v) for v in d.values()), default=0.0)
        if isinstance(d, (list, tuple)):
            return max((_tactile_max(v) for v in d), default=0.0)
        return float(d)
    except (TypeError, ValueError):
        return 0.0


def arm_state_shm_probe() -> None:
    """桥状态 SHM: 布局 / 新鲜度 / dq、tau 概览。"""
    print("\n== 8. 桥状态 SHM(/dev/shm/r1ghand_bridge_state)")
    p = Path(STATE_SHM_PATH)
    if not p.exists():
        verdict("桥状态 SHM 存在", False,
                "新版桥(r1_arm_json_bridge)还没跑,或 robot APP/网络没就绪")
        return
    try:
        buf1 = p.read_bytes()
    except OSError as exc:
        verdict("桥状态 SHM 可读", False, str(exc))
        return
    size = len(buf1)
    if size >= STATE_FULL.size:
        fmt = STATE_FULL
        layout = "新版 176B(q+dq+tau)"
    elif size >= STATE_OLD.size:
        fmt = STATE_OLD
        layout = ("旧版 52B(只有 q → 桥二进制是旧的,recorder 将降级为不记 dq/tau)")
    else:
        verdict("桥状态 SHM 布局", False, f"大小异常 {size}B")
        return
    try:
        v1 = fmt.unpack_from(buf1, 0)
    except struct.error as exc:
        verdict("桥状态 SHM 布局", False, f"解包失败 {exc}")
        return
    time.sleep(0.6)
    buf2 = p.read_bytes()
    live = False
    if fmt is STATE_FULL and len(buf2) >= fmt.size:
        v2 = fmt.unpack_from(buf2, 0)
        live = v2[40] != v1[40]          # seq 推进
    else:
        live = buf2 != buf1              # 旧版无 seq:字节有变化即认为在写
    verdict("桥状态 SHM 布局", True, layout)
    verdict("桥正在推状态", live,
            "False → 桥进程没跑 / 没收到 robot 状态(见桥启动日志)")
    if fmt is STATE_FULL:
        q, dq, tau = list(v1[0:13]), list(v1[13:26]), list(v1[26:39])
    else:
        q = list(v1[0:13])
        dq = tau = None
    print("  [INFO] q(rad,前 6):", [round(x, 3) for x in q[:6]])
    if dq is not None:
        print("  [INFO] dq:", f"{min(dq):+.3f} ~ {max(dq):+.3f}",
              "(静止应≈0;动起来再记,单位 rad/s 待标定)")
        print("  [INFO] tau:", f"{min(tau):+.3f} ~ {max(tau):+.3f}",
              "(静止≈0 或含重力静力矩;单位 Nm 待标定)")


def main() -> None:
    ap = argparse.ArgumentParser(description="采集链路上电探针(只观察,零运动指令)")
    ap.add_argument("--adapter", default=None, help="EtherCAT 网卡(默认取 config)")
    ap.add_argument("--idle", type=float, default=4.0, help="静止观测秒数")
    ap.add_argument("--wiggle", type=float, default=12.0, help="引导活动观测秒数")
    ap.add_argument("--selfcheck", action="store_true", help="仅环境检查,不碰硬件")
    args = ap.parse_args()

    if args.selfcheck:
        sys.exit(0 if check_env() else 1)

    if not check_env() or ring_writer_conflict():
        sys.exit(1)

    from config import load_config
    CONFIG = load_config()
    adapter = args.adapter or CONFIG.hardware.adapter
    slave_offset = CONFIG.hardware.slave_offset

    # 延迟 import: 本文件须可独立 py_compile;硬件依赖进 main 才加载
    sys.path.insert(0, str(SCRIPT_DIR))
    import hand_hardware as HW
    import record_ipc as IPC

    print(f"== 探针启动: adapter={adapter} slave_offset={slave_offset}\n"
          f"   只观察、不发运动指令。请确保双手已上电;需要桥数据时先起新版桥。")

    mgr = HW.HandHardwareManager(adapter=adapter, slave_offset=slave_offset)
    sides = ("left", "right")
    for side in sides:
        try:
            ok = bool(mgr.connect(side))
        except Exception as exc:
            ok = False
            print(f"[connect] {side}: 异常 {exc}")
        verdict(f"连接 {side} 手", ok,
                "" if ok else "查 EtherCAT 线/从站上电/网卡,或 --adapter 指定")
        if not ok:
            mgr.close_all()
            print_summary()
            sys.exit(1)

    # ---- 身份(连接时 hand_hardware 已在诊断日志打过 [IDENT]) ----
    for side in sides:
        info = mgr.get_device_info(side) or {}
        if "error" in info:
            verdict(f"{side} 手身份", False, info["error"])
            continue
        htype = str(info.get("hand_type", ""))
        expect = "left" if side == "left" else "right"
        ok_type = expect in htype.lower() or \
            (side == "left" and htype.lower() in ("1", "左手")) or \
            (side == "right" and htype.lower() in ("2", "右手"))
        verdict(f"{side} 手身份", True,
                f"{info.get('name')} fw={info.get('firmware')} "
                f"hw={info.get('hardware')} ser={info.get('serial')} "
                f"type={htype}" + ("" if ok_type else
                                   " ⚠ hand_type 与安装位疑似不符(手装反/固件刷反?)"))

    # ---- 连续观测: 静止窗口 → 活动窗口 ----
    print(f"\n== 观测: 先静止 {args.idle:.0f}s,再活动 {args.wiggle:.0f}s ==")
    print("   静止阶段请勿触碰双手。活动阶段按提示弯屈手指并按压。\n")

    readers = {s: IPC.HandRingReader(s) for s in sides}
    if any(not readers[s].valid for s in sides):
        for s in sides:
            verdict(f"{s} 反馈环可见", readers[s].valid, "写端没建环?")
        mgr.close_all()
        sys.exit(1)
    verdict("反馈环可见", True, "写端 pid: " +
            ", ".join(f"{s}={readers[s].writer_pid}" for s in sides))

    # 每侧统计
    st_all = {}
    for s in sides:
        st_all[s] = {
            "n_frames": 0, "seen_ids": set(),
            "idle_angle": {},          # j -> [deg,...]  静止零位检查
            "peak_speed": {}, "peak_torque": {},          # j -> |max| (全窗口)
            "prev": None, "spdt_sum": 0.0, "dtheta_sum": 0.0,
            "moved": set(),
        }

    def handle_batch(side: str, kinds, ts, f, wiggle_on: bool) -> None:
        """处理一批环事件。f:(N,60) pos(rad)/speed/torque 已按 id-1 摆放。"""
        st = st_all[side]
        for i in range(len(kinds)):
            row = f[i]
            st["n_frames"] += 1
            for j in range(18):
                if not math.isnan(row[j]):
                    st["seen_ids"].add(j + 1)
                vj = row[18 + j]
                if not math.isnan(vj) and abs(float(vj)) > abs(st["peak_speed"].get(j, 0.0)):
                    st["peak_speed"][j] = abs(float(vj))
                tj = row[36 + j]
                if not math.isnan(tj) and abs(float(tj)) > abs(st["peak_torque"].get(j, 0.0)):
                    st["peak_torque"][j] = abs(float(tj))
            if not wiggle_on:
                for j in range(18):
                    if not math.isnan(row[j]):
                        st["idle_angle"].setdefault(j, []).append(math.degrees(float(row[j])))
            elif st["prev"] is not None:
                # 速度单位积分: 用相邻两帧差分
                dt = (ts[i] - st["prev"]["t"]) / 1e9
                if 0 < dt < 1.0:
                    for j in range(18):
                        vj, vj0 = row[18 + j], st["prev"]["v"][j]
                        if (not math.isnan(vj) and not math.isnan(vj0)
                                and abs(float(vj)) > 0.2
                                and not math.isnan(row[j])
                                and not math.isnan(st["prev"]["p"][j])):
                            st["spdt_sum"] += abs(float(vj)) * dt
                            dth = abs(float(row[j]) - float(st["prev"]["p"][j]))
                            if dth < 0.6:            # 丢弃错帧跳变
                                st["dtheta_sum"] += dth
                                st["moved"].add(j)
            if wiggle_on:
                st["prev"] = {"t": ts[i], "p": row[0:18].copy(), "v": row[18:36].copy()}

    def drain_all(wiggle_on: bool) -> None:
        for s in sides:
            kinds, ts, f = readers[s].drain()
            if len(kinds):
                handle_batch(s, kinds, ts, f, wiggle_on)

    # 静止窗口
    t_end = time.monotonic() + args.idle
    while time.monotonic() < t_end:
        time.sleep(0.03)
        drain_all(wiggle_on=False)

    for s in sides:
        st = st_all[s]
        rate = st["n_frames"] / args.idle if args.idle else 0.0
        verdict(f"{s} 反馈频率", st["n_frames"] > 0, f"{rate:.1f} Hz")
        # 零位: 自然张开应≈0°
        off = sorted(j for j, lst in st["idle_angle"].items()
                     if abs(sum(lst) / len(lst)) > 5.0)
        names = [f"{HW.JOINT_SLOT_NAMES[j] or 'id' + str(j + 1)}"
                 f"({sum(st['idle_angle'][j]) / len(st['idle_angle'][j]):+.0f}°)"
                 for j in off]
        verdict(f"{s} 零位≈0°", not off,
                "各关节静止均值 <5°" if not off
                else "偏离较大,查角度换算/编码器零点: " + ", ".join(names))
        # 实际 id 集合 vs config
        cfg_ids = {int(v) for v in HW.JOINT_BASE_TO_GHAND_ID.values()}
        miss = sorted(cfg_ids - st["seen_ids"])
        extra = sorted(st["seen_ids"] - cfg_ids)
        note = ""
        if miss:
            note += f"config 有但未上报: {miss};"
        if extra:
            note += f"config 无但上报: {extra};"
        verdict(f"{s} id 集合与 config 一致", not miss and not extra,
                note if note else f"上报 {len(st['seen_ids'])} 个 id,与 config 吻合")

    print(f"\n  活动阶段 {args.wiggle:.0f}s: 请缓慢、连续地来回弯屈 1~2 根手指"
          f"(一个来回约 1s),并用指尖轻压桌面/物体几次。\n")
    for s in sides:
        mgr.tactile_open(s)
    tact = {s: [] for s in sides}
    t_end = time.monotonic() + args.wiggle
    while time.monotonic() < t_end:
        time.sleep(0.03)
        drain_all(wiggle_on=True)
        for s in sides:
            d = mgr.get_tactile_data(s)
            if d is not None:
                tact[s].append(d)
    for s in sides:
        try:
            mgr.tactile_close(s)
        except Exception:
            pass

    # ---- 速度单位判定 ----
    for s in sides:
        st = st_all[s]
        if st["dtheta_sum"] > 0.02 and st["spdt_sum"] > 0.3:
            ratio = st["spdt_sum"] / st["dtheta_sum"]
            unit = "deg/s" if ratio > 5 else ("rad/s" if ratio > 0.2 else "?")
            verdict(f"{s} speed 单位", unit in ("deg/s", "rad/s"),
                    f"Σ|v·dt|/Σ|Δθ| = {ratio:.2f} → {unit}"
                    f"(≈57.3=deg/s,≈1=rad/s)")
            if unit == "deg/s":
                print("    ⚠ 现 hand_hardware 把 speed 原样写环;若为 deg/s 且要与"
                      "rad 角度对齐,需在写环处再 /57.2958")
        else:
            verdict(f"{s} speed 单位", False,
                    f"活动量不足(Σ|v·dt|={st['spdt_sum']:.3f},Σ|Δθ|="
                    f"{st['dtheta_sum']:.3f}) — 重跑并加大动作")
        if st["moved"]:
            print("  [INFO] 活动到关节:", ", ".join(
                f"{HW.JOINT_SLOT_NAMES[j] or 'id' + str(j + 1)}(id{j + 1})"
                for j in sorted(st["moved"])))
        tmax = max(st["peak_torque"].values(), default=0.0)
        noise = max((v for j, v in st["peak_torque"].items()
                     if j not in st["moved"]), default=0.0)
        if tmax:
            print(f"  [INFO] {s} torque 峰值 |τ|={tmax:.3g}"
                  + (f",未活动关节噪声 {noise:.3g}(阈值参考两者之间)"
                     if noise else ""))

    # ---- 触觉 ----
    for s in sides:
        if not tact[s]:
            verdict(f"{s} 触觉数据", False, "tactile_open 后没取到数据")
            continue
        d0 = tact[s][0]
        desc0 = _desc_tactile(d0)
        mx = [_tactile_max(d) for d in tact[s]]
        changed = max(mx, default=0.0) != min(mx, default=0.0)
        verdict(f"{s} 触觉数据", True,
                f"{desc0};max={max(mx, default=0.0):g},min={min(mx, default=0.0):g}"
                + (",按压有变化 ✓" if changed else ",按压期间无变化 ✗(查线束/贴面)"))

    arm_state_shm_probe()

    mgr.close_all()
    print_summary()
    fails = [it for it, p, _ in VERDICTS if not p]
    if fails:
        print("未通过项(照说明处理后重跑;探针可反复跑):")
        for it in fails:
            print("  ✗", it)
        sys.exit(1)
    print("全部通过 —— 采集链路字段就绪,可上线 record_episode.py 实测。")


def print_summary() -> None:
    n_pass = sum(1 for _, p, _ in VERDICTS if p)
    print("\n== 汇总 ==")
    for item, p, note in VERDICTS:
        print(f"  [{'PASS' if p else 'FAIL'}] {item}" + (f" — {note}" if note else ""))
    print(f"  ({n_pass}/{len(VERDICTS)} 通过)")


if __name__ == "__main__":
    main()
