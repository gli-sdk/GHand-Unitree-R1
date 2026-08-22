#!/usr/bin/env python3


from __future__ import annotations

import json
import mmap
import os
import select
import struct
import sys
import time
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config
CONFIG = load_config()

SHM_CMD_NAME = CONFIG.hardware.shm.cmd_name
SHM_STATE_NAME = CONFIG.hardware.shm.state_name
CMD_SIZE = CONFIG.hardware.shm.cmd_size
STATE_SIZE = CONFIG.hardware.shm.state_size
JOINT_NAMES = tuple(CONFIG.hardware.shm.joint_idx.keys())
RECORDINGS_DIR = CONFIG.paths.package.recordings_real
HZ = 20


def open_shm(name: str, size: int, writable: bool):

    path = "/dev/shm" + name
    if not os.path.exists(path):
        raise FileNotFoundError(
            f"找不到 {path} —— 请先启动 r1_arm_json_bridge（它连机器人并创建共享内存）"
        )
    flags = os.O_RDWR if writable else os.O_RDONLY
    fd = os.open(path, flags)
    prot = mmap.PROT_READ | (mmap.PROT_WRITE if writable else 0)
    return mmap.mmap(fd, size, mmap.MAP_SHARED, prot)


def main() -> int:
    cmd_mm = open_shm(SHM_CMD_NAME, CMD_SIZE, writable=True)
    state_mm = open_shm(SHM_STATE_NAME, STATE_SIZE, writable=False)
    print("[teach_drag] 已连接共享内存（bridge 必须已在运行）")

    counter = 0

    def read_q():

        try:
            state_mm.seek(0)
            return list(struct.unpack("f" * 13, state_mm.read(STATE_SIZE)))
        except Exception as exc:
            print(f"[teach_drag] 读状态失败: {exc}")
            return None

    def set_mode(mode: int) -> None:

        nonlocal counter
        counter += 1
        q = read_q()
        targets = q if q is not None else [0.0] * 13
        cmd_mm.seek(0)
        cmd_mm.write(struct.pack("ii" + "f" * 13, mode, counter, *targets))


    print("[teach_drag] 手臂切换为松软（零刚度，会因重力下垂）…")
    set_mode(2)
    time.sleep(0.3)


    print("[teach_drag] 请扶住手臂，摆到起始姿态后按 回车 开始录制…")
    while True:
        r, _, _ = select.select([sys.stdin], [], [], 0.05)
        if r:
            sys.stdin.readline()
            break

    frames: list[list[float]] = []
    print(f"[teach_drag] 录制中（{HZ}Hz）… 拖完轨迹后按 回车 结束")
    while True:
        r, _, _ = select.select([sys.stdin], [], [], 0.05)
        if r:
            sys.stdin.readline()
            break
        q = read_q()
        if q is not None:
            frames.append(q)
            if len(frames) % (HZ * 2) == 0:
                print(f"[teach_drag] 已录 {len(frames)} 帧（{len(frames) / HZ:.1f}s）")


    set_mode(1)
    print("[teach_drag] 手臂已恢复刚度，锁在当前位姿")

    if not frames:
        print("[teach_drag] 未录到数据，不保存")
        return 0

    os.makedirs(RECORDINGS_DIR, exist_ok=True)
    path = RECORDINGS_DIR / f"teach_drag_{time.strftime('%Y%m%d_%H%M%S')}.json"
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"frames": frames, "hz": HZ, "joints": 13}, f, ensure_ascii=False)
    print(f"[teach_drag] 已保存 {len(frames)} 帧 → {path}")
    print("[teach_drag] 可在 GUI 里点「回放」加载该文件")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except FileNotFoundError as exc:
        print(f"[teach_drag] {exc}")
        raise SystemExit(1)
    except KeyboardInterrupt:
        print("\n[teach_drag] 中断。若仍在松软状态，请重启 bridge 或从 GUI 写 active=1 恢复。")
        raise SystemExit(1)

