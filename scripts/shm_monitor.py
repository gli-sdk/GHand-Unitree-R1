#!/usr/bin/env python3

import mmap
import os
import struct
import time

CMD = "/dev/shm/r1ghand_bridge_shm"
STATE = "/dev/shm/r1ghand_bridge_state"

mc = ms = None
try:
    mc = mmap.mmap(os.open(CMD, os.O_RDWR), 64, mmap.MAP_SHARED, mmap.PROT_READ)
except Exception as e:
    print("[monitor] cmd shm open failed:", e)
try:
    ms = mmap.mmap(os.open(STATE, os.O_RDWR), 52, mmap.MAP_SHARED, mmap.PROT_READ)
except Exception as e:
    print("[monitor] state shm open failed:", e)

last = None
print("[monitor] waiting for writes... (Ctrl+C to stop)")
while True:
    mode = counter = 0
    targets = [0.0] * 13
    state = [0.0] * 13
    if mc is not None:
        mc.seek(0)
        mode, counter = struct.unpack("ii", mc.read(8))
        targets = struct.unpack("f" * 13, mc.read(52))
    if ms is not None:
        ms.seek(0)
        state = struct.unpack("f" * 13, ms.read(52))
    if counter != last:
        print(f"[monitor] mode={mode} counter={counter} "
              f"tgt_q9={targets[9]:.4f}  fb_q9={state[9]:.4f}  "
              f"tgt_q0={targets[0]:.4f}  fb_q0={state[0]:.4f}")
        last = counter
    time.sleep(0.05)

