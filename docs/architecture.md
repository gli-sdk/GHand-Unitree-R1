# Control architecture

[Home](../README.md) · [Joint order](hardware.md)

```text
PICO 4 → ConsoleDemo → src/pico/reader.py → /tmp/r1_pico_state.json
  ├─ pico_sim_teleop.py → tmp/r1ghand_control.json → Isaac Lab
  └─ control_r1ghand_gui_direct.py
       ├─ POSIX SHM ↔ r1_arm_json_bridge ↔ DDS ↔ R1 A5
       └─ hand_hardware.py ↔ EtherCAT ↔ GHand5 × 2
```

## Simulation

[arm_ik_official.py](../src/retargeting/arm_ik_official.py) solves arm targets using CasADi and the Pinocchio model cache. The simulator writes `tmp/r1ghand_state.json`. Object commands and feedback use `tmp/r1ghand_object_ctrl.json` and `tmp/r1ghand_object_state.json`. These paths are relative to the repository, while PICO state is in the system `/tmp`.

## Real robot

[arm_ik.py](../src/retargeting/arm_ik.py) uses the [R1 A5 model](../urdf/r1_a5.urdf). The [DDS bridge](../scripts/GHand-R1-real/r1_arm_json_bridge.cpp) publishes `rt/lowcmd` and subscribes to `rt/lowstate`. Both hands share a single EtherCAT master.

| Shared memory | Layout |
|---|---|
| `/r1ghand_bridge_shm` | Two int32 fields (mode, write counter) and 13 float32 targets. The payload is 60 bytes. The GUI configuration specifies 64 bytes. |
| `/r1ghand_bridge_state` | 176 bytes. Position, velocity and torque arrays of 13 floats each, 4 bytes of padding, timestamp and sequence number. |
| `/r1ghand_bridge_diag` | 8-byte header and 35 motor slots of 16 bytes each. |
| `/r1ghand_bridge_headoff` | Two float32 head offsets, reset on bridge startup. |

Command modes are hold (0), motion (1) and limp (2). Keep [hardware.yaml](../config/hardware.yaml), the GUI and the bridge in sync when changing field order or sizes.
