#!/usr/bin/env python3
"""R1 头+腰回手眼标定参考位 + 手臂徒手拖拽（独立 CLI，一条指令全流程）。

用法（在 GHand-R1-real 目录下，一条指令即可）:
    python3 goto_head_waist_ref.py

流程:
  1) 桥没在跑 → 自动按原命令在后台启动（原命令文本一字不变，
     日志写 r1_arm_json_bridge.log）；桥已在跑 → 直接复用。
     若在跑的是旧版桥（没有徒手拖拽功能），脚本会检测并给出提示。
  2) 头/腰自动到标定参考位（calib/head_ref.json）并伺服锁住。
  3) 10 个手臂电机进入徒手拖拽（kp=kd=0）——随便用手掰。
  4) 回车 = 锁定/解锁手臂切换（锁定后手臂伺服停在当前位姿，供采集脚本记录）；
     Ctrl+C = 锁定手臂并退出（头/腰始终锁在参考位）。

--hold: 手臂不拖拽，始终伺服保持原位（旧版桥也可用）。

机制: 桥 2kHz 读共享内存 /r1ghand_bridge_shm（active/write_counter/targets[13]），
实际关节角写 /r1ghand_bridge_state；逐电机 limp 标志在旁路共享内存
/r1ghand_bridge_limp（13 x int32，桥的增量扩展，旧版桥不读它）。
关节序: 0-4 左臂(肩pitch/roll/yaw/肘/腕roll), 5-9 右臂, 10=head_pitch,
11=head_yaw, 12=waist_yaw（config/hardware.yaml 的 hardware.shm.joint_idx）。
"""
import argparse
import json
import math
import mmap
import os
import select
import struct
import subprocess
import sys
import time
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
BRIDGE_BIN = SCRIPT_DIR / "r1_arm_json_bridge"
BRIDGE_LOG = SCRIPT_DIR / "r1_arm_json_bridge.log"
BRIDGE_IFACE = "enx00e01b262837"       # 与用户原命令中的网卡一致
# 原命令里 LD_LIBRARY_PATH 指向的路径（保持原样传入子进程环境）
BRIDGE_LD_LIBRARY_PATH = str(Path.home() / "unitree_sdk2" / "thirdparty" / "lib" / "x86_64")

SHM_CMD_NAME = "/r1ghand_bridge_shm"      # 与桥内 SHM_NAME、config/hardware.yaml 一致
SHM_STATE_NAME = "/r1ghand_bridge_state"
SHM_LIMP_NAME = "/r1ghand_bridge_limp"    # 桥内 SHM_LIMP_NAME（逐电机 limp 标志, 13 x int32）
SHM_CMD_SIZE = 64
# state shm 现为 14 个 float（13 关节 + 1 心跳槽），与桥内 STATE_SLOTS、config/hardware.yaml 一致。
# 不能再用 52：ftruncate 会截短新桥的 56 字节映射 → 桥访问尾部心跳槽时 SIGBUS。
SHM_STATE_SIZE = 56
SHM_LIMP_SIZE = 52
N_JOINTS = 13
ARM_IDX = list(range(10))                 # 0-9: 左右臂 10 个电机
HEAD_PITCH_IDX, HEAD_YAW_IDX, WAIST_YAW_IDX = 10, 11, 12
JOINT_NAMES = {HEAD_PITCH_IDX: "head_pitch", HEAD_YAW_IDX: "head_yaw",
               WAIST_YAW_IDX: "waist_yaw"}
# 桥内 LIMIT_LO/HI 对应这三个电机（超出会被桥 clamp，这里提前告警）
JOINT_LIMITS = {HEAD_PITCH_IDX: (-0.6283, 0.6283),
                HEAD_YAW_IDX: (-1.8326, 1.8326),
                WAIST_YAW_IDX: (-2.618, 2.618)}

HEAD_REF_FILE = SCRIPT_DIR / "hand_eye_calib" / "calib" / "head_ref.json"


def find_bridge_pids():
    try:
        out = subprocess.run(["pgrep", "-f", "r1_arm_json_bridge"],
                             capture_output=True, text=True, timeout=3)
        return [int(p) for p in out.stdout.split() if p.strip().isdigit()]
    except Exception:
        return []


def bridge_is_current(pid):
    """运行中的桥进程是否就是磁盘上的新版二进制（旧版无逐电机 limp）。"""
    try:
        exe = os.readlink(f"/proc/{pid}/exe")
    except OSError:
        return True      # 读不到就按新版处理
    if exe.endswith(" (deleted)"):        # 二进制被重编译替换过 → 进程还是旧的
        return False
    try:
        return os.stat(exe).st_mtime >= BRIDGE_BIN.stat().st_mtime
    except OSError:
        return True


def spawn_bridge(iface):
    """后台启动桥，命令与原命令逐字一致（./r1_arm_json_bridge <iface>）。"""
    env = dict(os.environ)
    env["LD_LIBRARY_PATH"] = BRIDGE_LD_LIBRARY_PATH
    logf = open(BRIDGE_LOG, "ab")
    proc = subprocess.Popen([str(BRIDGE_BIN), iface], cwd=str(SCRIPT_DIR), env=env,
                            stdout=logf, stderr=subprocess.STDOUT,
                            start_new_session=True)
    logf.close()
    return proc


def open_shm():
    """打开 cmd/state 两块共享内存（与 GUI 相同的 /dev/shm 路径）。"""
    cmd_fd = os.open("/dev/shm" + SHM_CMD_NAME, os.O_RDWR | os.O_CREAT)
    os.ftruncate(cmd_fd, SHM_CMD_SIZE)
    mm_cmd = mmap.mmap(cmd_fd, SHM_CMD_SIZE, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
    os.close(cmd_fd)
    st_fd = os.open("/dev/shm" + SHM_STATE_NAME, os.O_RDWR | os.O_CREAT)
    os.ftruncate(st_fd, SHM_STATE_SIZE)
    mm_state = mmap.mmap(st_fd, SHM_STATE_SIZE, mmap.MAP_SHARED, mmap.PROT_READ)
    os.close(st_fd)
    return mm_cmd, mm_state


def open_limp_shm():
    """打开逐电机 limp 标志共享内存（旧版桥忽略它，写了也无副作用）。"""
    fd = os.open("/dev/shm" + SHM_LIMP_NAME, os.O_RDWR | os.O_CREAT)
    os.ftruncate(fd, SHM_LIMP_SIZE)
    mm_limp = mmap.mmap(fd, SHM_LIMP_SIZE, mmap.MAP_SHARED,
                        mmap.PROT_READ | mmap.PROT_WRITE)
    os.close(fd)
    return mm_limp


def read_limp_flags(mm_limp):
    mm_limp.seek(0)
    return list(struct.unpack('i' * N_JOINTS, mm_limp.read(SHM_LIMP_SIZE)))


def write_limp_flags(mm_limp, flags):
    mm_limp.seek(0)
    mm_limp.write(struct.pack('i' * N_JOINTS, *flags))


def read_state(mm_state):
    mm_state.seek(0)
    # 只读前 13 个 float（心跳槽在尾部，忽略）
    return struct.unpack('f' * N_JOINTS, mm_state.read(N_JOINTS * 4))


def write_cmd(mm_cmd, targets):
    """以 active=1 写入 cmd 共享内存（连写两次，规避桥模式切换当拍的重锁竞争）。"""
    mm_cmd.seek(0)
    active, counter = struct.unpack('ii', mm_cmd.read(8))
    for k in (1, 2):
        mm_cmd.seek(0)
        mm_cmd.write(struct.pack('ii' + 'f' * N_JOINTS, 1, counter + k, *targets))
        time.sleep(0.01)


def wait_bridge_ready(mm_state, proc, timeout):
    """桥自动启动后，等它连上真机（state 出现非零反馈）。"""
    t0 = time.time()
    while time.time() - t0 < timeout:
        if any(v != 0.0 for v in read_state(mm_state)):
            return True
        if proc is not None and proc.poll() is not None:
            return False
        time.sleep(0.2)
    return False


def main():
    ap = argparse.ArgumentParser(description="R1 头+腰回标定参考位，手臂徒手拖拽")
    ap.add_argument("--hold", action="store_true",
                    help="手臂不拖拽，始终伺服保持原位（旧版桥也可用）")
    ap.add_argument("--iface", default=BRIDGE_IFACE,
                    help=f"桥用网卡（默认 {BRIDGE_IFACE}，与原命令一致）")
    ap.add_argument("--tol", type=float, default=0.01,
                    help="到位判据 (rad, 默认 0.01 ≈ 0.57°，小于求解门控 0.03)")
    ap.add_argument("--timeout", type=float, default=5.0, help="等待到位超时 (s)")
    ap.add_argument("--bridge-wait", type=float, default=15.0,
                    help="自动启动桥后等待连上真机的超时 (s)")
    args = ap.parse_args()

    if not HEAD_REF_FILE.exists():
        print(f"[goto] 未找到参考位文件 {HEAD_REF_FILE}")
        print("[goto] 请先在 GUI「R1手臂」页点「记住当前位为参考位」，或手动创建该 JSON")
        return 1
    refs = json.loads(HEAD_REF_FILE.read_text(encoding="utf-8"))
    goals = {HEAD_PITCH_IDX: float(refs["head_pitch"]),
             HEAD_YAW_IDX: float(refs["head_yaw"])}
    if "waist_yaw" in refs:   # 旧文件缺腰部 → 只回头部
        goals[WAIST_YAW_IDX] = float(refs["waist_yaw"])

    # ---- 桥进程: 没在跑 → 自动用原命令后台拉起; 在跑 → 复用（旧版则提示）----
    pids = find_bridge_pids()
    spawned = None
    if not pids:
        print("[goto] 未检测到桥进程，按原命令自动后台启动"
              f"（./r1_arm_json_bridge {args.iface}，日志 {BRIDGE_LOG.name}）...")
        spawned = spawn_bridge(args.iface)
    else:
        old = [p for p in pids if not bridge_is_current(p)]
        if old:
            print("[goto] ⚠ 正在运行的桥是旧版（没有徒手拖拽功能，检测于 /proc/<pid>/exe）。")
            if not args.hold:
                print("[goto] 请先停掉旧桥，再重跑本指令（会自动拉起新版桥，原命令不变）:")
                print("      pkill -f r1_arm_json_bridge")
                print("      python3 goto_head_waist_ref.py")
                return 1
            print("[goto] 当前 --hold 模式不依赖新功能，继续执行（手臂不能拖拽）。")
        if len(pids) > 1:
            print("[goto] ⚠ 检测到多个桥进程，它们会互相抢发指令，建议 pkill 后只留一个。")

    mm_cmd, mm_state = open_shm()
    if spawned is not None:
        print("[goto] 等待桥连上真机...")
        if not wait_bridge_ready(mm_state, spawned, args.bridge_wait):
            print(f"[goto] ⚠ {args.bridge_wait:.0f}s 内未收到真机反馈。"
                  f"看 {BRIDGE_LOG.name} 排查（机器人是否在线？），桥已留在后台。")
            return 1
        print("[goto] 桥已连上真机。")

    q = read_state(mm_state)
    if all(v == 0.0 for v in q):
        print("[goto] 警告: 真机关节反馈全为 0（桥未连上机器人？），已中止，避免瞎动。")
        return 1

    # 防御: 清掉上次拖拽可能残留的逐电机 limp 标志（若有，手臂先锁定在当前位姿）
    mm_limp = open_limp_shm()
    flags = read_limp_flags(mm_limp)
    if any(flags):
        print("[goto] 检测到残留的手臂拖拽标志，已清除（手臂锁定在当前位姿）。")
        write_limp_flags(mm_limp, [0] * N_JOINTS)

    print(f"[goto] 参考位 ({HEAD_REF_FILE.name}, {refs.get('ts', '')}):")
    for idx in goals:
        print(f"[goto]   {JOINT_NAMES[idx]:<12} {math.degrees(goals[idx]):+.2f}°"
              f"  当前 {math.degrees(q[idx]):+.2f}°")

    # 手臂保持原位: targets[0:10] = 当前实测值；只命令头+腰三个电机
    targets = list(q)
    for idx, goal in goals.items():
        lo, hi = JOINT_LIMITS[idx]
        if not (lo <= goal <= hi):
            print(f"[goto] 警告: {JOINT_NAMES[idx]} 参考值 {goal:.3f} 超出桥限位"
                  f" [{lo:.2f}, {hi:.2f}]，按边界下发")
            goal = max(lo, min(hi, goal))
        targets[idx] = goal

    # active=1（伺服）。若此前是拖拽模式(active=2)，桥在切换当拍会把目标重锁为当前值，
    # 因此 write_cmd 连写两次（隔 10ms）确保目标被锁存
    mm_cmd.seek(0)
    active, _ = struct.unpack('ii', mm_cmd.read(8))
    if active == 2:
        print("[goto] 检测到当前为拖拽模式(limp)，已切回伺服；手臂当前位将被保持。")
    write_cmd(mm_cmd, targets)

    print("[goto] 命令已下发，等待到位...")
    t0 = time.time()
    last_line = ""
    while True:
        q = read_state(mm_state)
        errs = {idx: abs(q[idx] - targets[idx]) for idx in goals}
        line = ("[goto] " + "  ".join(
            f"{JOINT_NAMES[i]} {math.degrees(q[i]):+6.1f}°→{math.degrees(targets[i]):+6.1f}°"
            for i in goals))
        if line != last_line:
            print(line)
            last_line = line
        if max(errs.values()) <= args.tol:
            print(f"[goto] ✅ 头+腰已到标定参考位（判据 {math.degrees(args.tol):.2f}°）。")
            break
        if time.time() - t0 > args.timeout:
            print(f"[goto] ⚠ 超时未到位（最大误差 {max(errs.values()) * 1000:.0f} mrad）。"
                  "检查桥是否在运行、电机是否被其他程序接管。")
            return 1
        time.sleep(0.05)

    if args.hold:
        print("[goto] 手臂保持伺服锁定在原位；需要徒手拖拽时去掉 --hold 重跑。")
        return 0

    # ---- 手臂徒手拖拽模式（头/腰保持伺服锁在参考位）----
    write_limp_flags(mm_limp, [1] * 10 + [0, 0, 0])
    print("[goto] 🔓 手臂已解锁：10 个手臂电机 kp=kd=0，现在就可以用手掰。")
    print("[goto]    回车 = 锁定手臂（伺服停在当前位姿，供采集记录）")
    print("[goto]    再按回车 = 重新解锁，继续掰下一个位姿")
    print("[goto]    Ctrl+C = 锁定手臂并退出（头/腰始终锁在参考位）")
    print("[goto]    （若手臂掰不动，说明桥还是旧版——停掉旧桥重跑本指令即可，原命令不变）")
    last_shown = [None] * N_JOINTS
    t_keep = t_print = time.time()
    locked = False
    try:
        while True:
            q = read_state(mm_state)
            # 周期性重申目标（手臂=当前值、头/腰=参考值），防 GUI 滑杆干扰参考位
            if time.time() - t_keep >= 0.5:
                t_keep = time.time()
                write_cmd(mm_cmd, list(q[:10]) + [targets[i] for i in (10, 11, 12)])
            if (not locked and time.time() - t_print >= 1.0
                    and (last_shown[0] is None
                         or max(abs(q[i] - last_shown[i]) for i in ARM_IDX) > 0.0087)):
                t_print = time.time()
                arms = " ".join(f"q{i}={math.degrees(q[i]):+7.1f}°" for i in ARM_IDX)
                print(f"[goto] 手臂(左0-4/右5-9): {arms}")
                last_shown = list(q)
            ready, _, _ = select.select([sys.stdin], [], [], 0.2)
            if ready:
                sys.stdin.readline()
                # 切换锁定/解锁: 先写标志（桥把目标重锁为当前值），再补写当前值，
                # 确保锁在现位、解锁也是从现位开始
                locked = not locked
                write_limp_flags(mm_limp, [0] * N_JOINTS if locked else [1] * 10 + [0, 0, 0])
                time.sleep(0.02)
                q = read_state(mm_state)
                write_cmd(mm_cmd, list(q[:10]) + [targets[i] for i in (10, 11, 12)])
                if locked:
                    print("[goto] 🔒 手臂已锁定在当前位姿（伺服保持），现在可以采集；"
                          "再按回车解锁。")
                else:
                    print("[goto] 🔓 手臂已解锁，继续徒手掰位姿。")
    except KeyboardInterrupt:
        print()
    finally:
        # 退出前锁定: 清标志 + 补写当前值（头/腰仍锁参考位）
        write_limp_flags(mm_limp, [0] * N_JOINTS)
        time.sleep(0.02)
        q = read_state(mm_state)
        write_cmd(mm_cmd, list(q[:10]) + [targets[i] for i in (10, 11, 12)])
    print("[goto] ✅ 手臂已锁定在当前位姿，头/腰保持在标定参考位。")
    print("[goto] 采集流程: 另开终端跑采集脚本（要求夹爪静止，锁定时记录）:")
    print("      cd ~/R1Ghand/scripts/GHand-R1-real/hand_eye_calib")
    print("      python3 capture_handeye_poses.py --side right --marker-len 0.08 --auto")
    print("[goto] 每采一组: 回车解锁 → 掰下一个位姿 → 回车锁定；全部采完 Ctrl+C。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
