#!/usr/bin/env python3


from __future__ import annotations

import argparse
import json
from pathlib import Path

RECORDINGS_DIR = Path(__file__).resolve().parents[2] / "recordings/sim"


ARM10_NAMES = [
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint", "left_elbow_joint", "left_wrist_roll_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_joint", "right_wrist_roll_joint",
]


def convert(inp: Path, out: Path) -> int:
    data = json.loads(inp.read_text(encoding="utf-8"))
    names = data.get("joint_names", [])
    frames = data.get("frames", [])
    period = float(data.get("period", 0.033))

    if not frames:
        print(f"[convert] {inp.name} 里没有帧，退出。")
        return 1


    if "waist_yaw_joint" in names:
        waist_idx = names.index("waist_yaw_joint")
    else:
        waist_idx = 12


    arm_q_of = lambda q: _arm10_by_name(names, q)

    out.parent.mkdir(parents=True, exist_ok=True)
    n = 0
    with out.open("w", encoding="utf-8") as f:
        header = {
            "version": 2,
            "mode": "converted_pico_recording",
            "rate_hz": int(round(1.0 / period)) if period > 0 else 30,
            "arm_joint_names": ARM10_NAMES + ["waist_yaw_joint"],
            "hand_joint_names": [],
            "source": str(inp),
        }
        f.write(json.dumps(header, ensure_ascii=False) + "\n")

        for fr in frames:
            q = fr["q"]
            arm10 = arm_q_of(q)
            waist = float(q[waist_idx]) if waist_idx < len(q) else 0.0
            f.write(json.dumps({"arm": arm10, "waist": waist}, ensure_ascii=False) + "\n")
            n += 1

        f.write(json.dumps({"frame_count": n}, ensure_ascii=False) + "\n")

    print(f"[convert] {n} 帧 → {out}")
    print(f"[convert] 腰部取值位 = {waist_idx}（{'waist_yaw_joint' if 'waist_yaw_joint' in names else '默认第12位'}）")
    print("[convert] 在 pico_sim_teleop.py 里点「▶ 回放」选这个文件即可预览。")
    return 0


def _arm10_by_name(names: list[str], q: list[float]) -> list[float]:

    if len(names) == len(q):
        out = []
        for nm in ARM10_NAMES:
            if nm in names:
                out.append(float(q[names.index(nm)]))
            else:
                break
        if len(out) == 10:
            return out
    return [float(x) for x in q[:10]]


def main() -> int:
    ap = argparse.ArgumentParser(description="out.json → 仿真回放 JSONL")
    ap.add_argument("input", help="实机录制 JSON（joint_names/frames/period 格式）")
    ap.add_argument("-o", "--output", help="输出 JSONL（默认 recordings/sim/<同名>.jsonl）")
    args = ap.parse_args()

    inp = Path(args.input)
    if not inp.is_file():
        print(f"[convert] 找不到文件: {inp}")
        return 1

    if args.output:
        out = Path(args.output)
    else:
        out = RECORDINGS_DIR / (inp.stem + "_sim.jsonl")

    return convert(inp, out)


if __name__ == "__main__":
    raise SystemExit(main())

