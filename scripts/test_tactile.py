#!/usr/bin/env python3

import sys, time, math
from pathlib import Path
sys.path.insert(0, str(Path.home() / "GHand-Python-SDK-V2.0.2" / "src"))
from ghand import GHand, JointCommand, ProductType, TactileSensorId
from ghand.ghand import CommType

HAND = "right"
ADAPTER = "eno1"

print(f"Connecting {HAND} hand on {ADAPTER}...")
hand = GHand(product_type=ProductType.G5, comm_type=CommType.ETHERCAT)
hand._comm._client.slave_index = 2

if not hand.open(ADAPTER):
    print("FAILED to open hand")
    sys.exit(1)

print(f"Connected: {hand.get_device_name()}")
print("Opening tactile sensors...")
hand.tactile_open()

print("\nSqueeze a finger! Reading forces every 0.3s (Ctrl+C to stop)...\n")
print(f"{'Time':>8s} | {'THUMB':>10s} | {'FF(食指)':>10s} | {'MF(中指)':>10s} | {'RF(无名指)':>10s} | {'LF(小指)':>10s}")
print("-" * 80)

t0 = time.monotonic()
try:
    while True:
        td = hand.get_tactile_data()
        if td:
            forces = {}
            for sid in TactileSensorId:
                info = td.get(sid)
                if info and info.resultant_force:
                    forces[sid.name] = f"{sum(abs(x) for x in info.resultant_force):.2f}N"
                else:
                    forces[sid.name] = "---"
            print(f"{time.monotonic()-t0:8.2f}s | {forces['THUMB']:>10s} | {forces['FF']:>10s} | {forces['MF']:>10s} | {forces['RF']:>10s} | {forces['LF']:>10s}", end='\r')
        else:
            print("No tactile data — sensors not returning data", end='\r')
        time.sleep(0.3)
except KeyboardInterrupt:
    print("\n\nDone.")
finally:
    hand.tactile_close()
    hand.close()

