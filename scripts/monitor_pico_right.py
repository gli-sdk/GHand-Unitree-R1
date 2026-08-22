#!/usr/bin/env python3


from __future__ import annotations

import json
import sys
import time
from pathlib import Path

STATE_FILE = Path("/tmp/r1_pico_state.json")

TRIGGER_TH = 0.5
GRIP_TH = 0.5
STICK_TH = 0.5
STATUS_INTERVAL = 1.5


def main() -> int:
    print("=" * 58)
    print("右手手柄按钮识别器")
    print("目标：找出【暂停键】 = 扳机 trigger（食指前面那个）")
    print("请一个一个按右手手柄上的按钮 / 扳机 / 握把。")
    print("按对会打印「✅ 正确」，按错会打印「❌ 错误」。")
    print("Ctrl+C 退出。")
    print("=" * 58)

    prev = {
        "trigger": 0.0,
        "grip": 0.0,
        "a": False,
        "b": False,
        "touch": False,
        "stick": False,
    }
    last_status = 0.0
    warned_no_trigger = False

    while True:
        state = None
        try:
            if STATE_FILE.is_file():
                state = json.loads(STATE_FILE.read_text(encoding="utf-8"))
        except Exception:
            state = None

        if state is None:
            if time.time() - last_status > 2.0:
                print("[无数据] 请先启动 Pico 桥: ./run_pico_dual_bridge.sh")
                last_status = time.time()
            time.sleep(0.2)
            continue

        r = state.get("right", {})

        has_trigger = "trigger" in r and r.get("trigger") is not None

        trigger = float(r.get("trigger") or 0.0) if has_trigger else 0.0
        grip = float(r.get("grip") or 0.0)
        a = bool(r.get("a_button"))
        b = bool(r.get("b_button"))
        touch = bool(r.get("thumbstick_touch"))
        ts = r.get("thumbstick") or [0.0, 0.0]
        try:
            stick = abs(float(ts[0])) > STICK_TH or abs(float(ts[1])) > STICK_TH
        except (TypeError, IndexError, ValueError):
            stick = False


        if has_trigger and trigger > TRIGGER_TH and prev["trigger"] <= TRIGGER_TH:
            print("✅ 正确！就是它 → 扳机(trigger)。长按 ≥1 秒 = 暂停 / 恢复")
        if grip > GRIP_TH and prev["grip"] <= GRIP_TH:
            print("❌ 错误 → 这是握把键(grip)，用来激活遥操，不是暂停键")
        if a and not prev["a"]:
            print("❌ 错误 → 这是 A 键")
        if b and not prev["b"]:
            print("❌ 错误 → 这是 B 键")
        if touch and not prev["touch"]:
            print("❌ 错误 → 这是摇杆(thumbstick)")
        if stick and not prev["stick"]:
            print("❌ 错误 → 这是摇杆(thumbstick)")

        prev.update(trigger=trigger, grip=grip, a=a, b=b, touch=touch, stick=stick)


        now = time.time()
        if now - last_status > STATUS_INTERVAL:
            if has_trigger:
                trig_str = f"{trigger:.2f}"
            else:
                trig_str = "未输出✗"
            print(f"  [实时] trigger={trig_str}  grip={grip:.2f}  "
                  f"A={int(a)}  B={int(b)}")
            if not has_trigger and not warned_no_trigger:
                print("  ⚠ 扳机(trigger)没有数据 —— 当前 Pico 读取器是旧版，")
                print("    需要重启 Pico 桥才能识别扳机：先 Ctrl+C 停掉桥，再 ./run_pico_dual_bridge.sh")
                warned_no_trigger = True
            last_status = now

        time.sleep(0.05)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\n退出。")

