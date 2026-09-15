# R1Ghand

**English** | [中文](README.zh.md)

Bimanual dexterous teleoperation for the Unitree R1 upper body (12 motors) equipped with two GHand5 five-finger dexterous hands. Two working scenarios are provided out of the box:

- **Simulation teleop** — Isaac Lab scene with the full R1 upper body + dual GHand5, teleoperated by a PICO 4 VR headset.
- **Real-robot teleop** — PICO teleop drives the real R1 A5 upper body over Unitree DDS and both GHand5 hands over EtherCAT, through a unified GUI.

> **Path convention**: `~/R1Ghand` refers to this repository wherever it appears in the documentation. The source contains no hard-coded absolute paths, so all commands below can be copied and run as-is after cloning into your home directory. External SDKs referenced via `~/...` are installed in §4, not bundled in this repo.

## 1. Requirements

| Requirement | Note |
|---|---|
| Ubuntu 22.04 | Tested environment |
| Python 3.11 (conda env `isaaclab_stable`) | Simulation |
| Python 3.10 (system, ROS2 Humble) | GUI and teleop scripts |
| Isaac Sim 5.1.0 + Isaac Lab 2.3.2 | Simulation only |
| ROS2 Humble (`/opt/ros/humble`) | Teleop scripts |
| NVIDIA GPU | Simulation only |
| PICO 4 headset + PICO PC service | Teleop (sim and real) |
| Unitree R1 A5 | Real-robot scenario only |
| 2× GHand5 + EtherCAT adapter (default `eno1`) | Real-robot scenario only |
| [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2) | Real-robot scenario only, installed in §4.2 |
| [GHand-Python-SDK](https://gitee.com/glitech/GHand-Python-SDK) | Hands, installed in §4.3 |

Simulation only → no real robot, no unitree_sdk2, no GHand SDK needed. Real robot only → no GPU, no Isaac environment needed.

## 2. Directory Layout

```
R1Ghand/
├── config/                     # Parameter decoupling: YAML configs + typed loader
│   ├── loader.py               # Frozen-dataclass loader, resolves all paths
│   ├── paths.yaml              # Package resources, runtime files, external SDK paths
│   ├── hardware.yaml           # EtherCAT, GHand5 joint ids/limits, SHM layout
│   ├── teleop.yaml             # Pico IPs/ports/thresholds, MANUS teleop paths
│   ├── physics.yaml            # Sim gains, friction, DIP coupling, table, grasp
│   ├── ik.yaml                 # IK parameters for both IK solvers
│   ├── assets.yaml             # Joint name tables, scene placement
│   ├── r1_poses.yaml           # Pose data (kept as-is, loaded by the loader)
│   └── r1ghand_hw.json         # Runtime-written adapter persistence (GUI)
├── src/                        # Reusable modules, independently importable/testable
│   ├── pico/
│   │   └── reader.py           # PICO ConsoleDemo stdout → state JSON (real teleop)
│   └── retargeting/
│       ├── arm_ik.py           # Real-robot IK (cleaned R1_A5_ArmIK, xr cache)
│       ├── head_frame.py       # Controller pose in play space → head reference frame
│       ├── pico_mapping.py     # Pico → dual-arm IK wrapper (head-frame anchor + delta)
│       └── arm_ik_official.py  # CasADi+IPOPT IK with elbow guidance (sim teleop)
├── scripts/
│   ├── GHand-R1-real/                # Real-robot case
│   │   ├── control_r1ghand_gui_direct.py   # Real-robot teleop GUI (Tkinter)
│   │   ├── hand_hardware.py          # pysoem EtherCAT driver, dual GHand5 shared master
│   │   ├── glove_state_bridge.py     # Glove gateway ROS2 topics → /tmp/r1_glove_state.json
│   │   ├── run_glove.sh              # Optional glove gateway + bridge launcher
│   │   ├── r1_arm_json_bridge.cpp    # C++ SHM ↔ DDS bridge for the real R1 (vendored)
│   │   ├── build_r1_bridges.sh       # Compiles the C++ bridge against unitree_sdk2
│   │   ├── sdk_slave_index.patch     # Patch for GHand-Python-SDK (dual-hand support)
│   │   ├── r1_a5_ik_xr.py            # Vendored R1_A5_ArmIK; cleaned copy in src/retargeting/arm_ik.py
│   │   ├── pico_dual_reader.py       # Original script of src/pico/reader.py (kept as-is)
│   │   └── hand_eye_calib/           # Hand-eye calibration tools (eye-to-hand)
│   ├── GHand-R1-sim/                 # Simulation case
│   │   ├── run_r1ghand.py            # Isaac Lab sim entry (--mode gui)
│   │   ├── pico_sim_teleop.py        # Pico state → sim control JSON, recording replay
│   │   ├── r1_a5_ik.py               # Pinocchio damped least-squares IK (pickle cache)
│   │   ├── r1_a5_ik_official.py      # Original script; logic now in src/retargeting/arm_ik_official.py
│   │   ├── build_r1ghand_urdf.py     # Regenerates urdf/R1Ghand.urdf
│   │   ├── build_r1ghand_mjcf.py     # Regenerates mjcf/R1Ghand.xml
│   │   ├── convert_to_usd.py         # URDF → USD conversion
│   │   ├── convert_recording_to_sim.py  # Real recordings → sim replay JSONL
│   │   └── diagnose_usd.py           # USD asset diagnostics
│   └── run_pico_dual_bridge.sh       # Shared launcher: PICO PC service + reader
├── meshes/                     # R1 and GHand5 STL meshes
├── mjcf/                       # r1_upper.xml, R1Ghand.xml, hand MJCF sources
├── urdf/                       # R1Ghand.urdf, ghand5_*.urdf, r1_a5.urdf + meshes
├── usd/v2/                     # R1Ghand.usda (sim scene asset)
├── tmp/                        # File-based IPC protocol files (runtime)
├── LICENSE                     # Apache-2.0
└── README.md / README.zh.md
```

`recordings/`, `external/` and old USD conversion versions exist locally but are gitignored; see §6 and §9.6 for regeneration.

## 3. Hardware and Joint Naming

### 3.1 R1 Upper Body (12 Motors)

| Motor | Axis | Range (rad) | Effort (N·m) |
|---|---|---|---|
| waist_roll | X | [-0.524, 0.524] | 60 |
| waist_yaw | Z | [-2.618, 2.618] | 60 |
| left_shoulder_pitch | Y | [-3.142, 2.094] | 60 |
| left_shoulder_roll | X | [-0.227, 2.478] | 60 |
| left_shoulder_yaw | Z | [-1.920, 1.920] | 33 |
| left_elbow | Y | [-0.976, 2.185] | 33 |
| left_wrist_roll | X | [-1.920, 1.920] | 33 |
| right_shoulder_pitch | Y | [-3.142, 2.094] | 60 |
| right_shoulder_roll | X | [-2.478, 0.227] | 60 |
| right_shoulder_yaw | Z | [-1.920, 1.920] | 33 |
| right_elbow | Y | [-0.976, 2.185] | 33 |
| right_wrist_roll | X | [-1.920, 1.920] | 33 |

The head (pitch/yaw) is also passed through the teleop channel; see the SHM layout below.

### 3.2 GHand5 Hands (13 Active Joints Each)

Two GHand5 hands are driven over one shared EtherCAT master: left hand slave index 0, right hand slave index 1. 13 actively commanded joints per hand:

| Joint | GHand ID | Range (deg) | Joint | GHand ID | Range (deg) |
|---|---|---|---|---|---|
| thumb_mcp | 1 | [0, 66] | middle_pip | 10 | [0, 90] |
| thumb_tmc_fe | 2 | [0, 50] | middle_mcp | 11 | [0, 90] |
| thumb_tmc_aa | 3 | [20, 90] | ring_pip | 13 | [0, 90] |
| thumb_tmc_ps | 4 | [-10, 60] | ring_mcp | 14 | [0, 90] |
| index_pip | 6 | [0, 80] | little_pip | 16 | [0, 74] |
| index_mcp | 7 | [0, 90] | little_mcp | 17 | [0, 90] |
| ff_mcp_aa | 8 | [-10, 10] | | | |

Aliases `ff_/mf_/rf_/lf_` map to index/middle/ring/little for glove teleop. The DIP joints are coupled to the PIP joints with ratio 0.67. TPDO sizes are 636/708 bytes. All ids and limits live in `config/hardware.yaml`.

### 3.3 Shared-Memory Layout (GUI ↔ C++ Bridge)

The real-robot GUI and the C++ DDS bridge exchange 13 joint values over POSIX shared memory:

| Index | Joint | Index | Joint |
|---|---|---|---|
| 0 | left_shoulder_pitch | 7 | right_shoulder_yaw |
| 1 | left_shoulder_roll | 8 | right_elbow |
| 2 | left_shoulder_yaw | 9 | right_wrist_roll |
| 3 | left_elbow | 10 | head_pitch |
| 4 | left_wrist_roll | 11 | head_yaw |
| 5 | right_shoulder_pitch | 12 | waist_yaw |
| 6 | right_shoulder_roll | | |

This layout must stay in sync between `config/hardware.yaml`, `control_r1ghand_gui_direct.py` and `r1_arm_json_bridge.cpp`; the full protocol is specified in §7.2.

## 4. Installation

### 4.1 Simulation Environment

```bash
conda create -n isaaclab_stable python=3.11 -y
conda activate isaaclab_stable
pip install isaacsim==5.1.0 isaaclab==2.3.2
python -c "import isaacsim; import isaaclab; print('sim env OK')"
```

For the teleop GUI on the system Python (3.10 with ROS2 Humble):

```bash
pip install pysoem pyyaml numpy
```

Optional, only for the IK scripts: `pip install pinocchio casadi`.

### 4.2 unitree_sdk2 + C++ Bridges (Real Robot)

```bash
git clone https://github.com/unitreerobotics/unitree_sdk2.git ~/unitree_sdk2
cd ~/unitree_sdk2 && mkdir -p build && cd build && cmake .. && make
```

Then compile both bridges from this repo:

```bash
~/R1Ghand/scripts/GHand-R1-real/build_r1_bridges.sh          # defaults to ~/unitree_sdk2
```

The script accepts an optional SDK root argument. Binaries land in `scripts/GHand-R1-real/` and are gitignored.

### 4.3 GHand-Python-SDK + Dual-Hand Patch

```bash
git clone https://gitee.com/glitech/GHand-Python-SDK.git ~/GHand-Python-SDK
pip install pysoem
cd ~/GHand-Python-SDK && patch -p1 < ~/R1Ghand/scripts/GHand-R1-real/sdk_slave_index.patch
```

The patch adds `slave_index` and `shared_master` parameters to the SDK's `EthercatClient` so both hands can share one bus (see FAQ §9.3).

### 4.4 PICO PC Service (Teleop)

The PICO 4 headset teleop requires the PICO robotics service installed at `/opt/apps/roboticsservice` (provides `ConsoleDemo`, `RoboticsServiceProcess` and the SDK libs). `scripts/run_pico_dual_bridge.sh` launches and monitors it, and is configurable through environment variables:

| Variable | Default | Meaning |
|---|---|---|
| `PICO_ROOT` | `/opt/apps/roboticsservice` | Service install directory |
| `PICO_PC_IP` | `192.168.1.184` | This PC's WiFi IPv4 (must match a local interface) |
| `PICO_SERVICE_PORT` | `63901` | PC service port the headset connects to |

The headset IP `192.168.1.36` lives in `config/teleop.yaml`.

### 4.5 Glove Gateway (Optional)

Data-glove teleop runs through the `ghand-io` gateway, a large external dependency that is **not bundled** in this repo (`external/ghand-io`, gitignored). If you have the gateway, place it under `external/ghand-io`; `scripts/GHand-R1-real/run_glove.sh` then starts the gateway (port 8080, override with `GATEWAY_PORT`), selects the `ghand5` mapping and runs `glove_state_bridge.py`, which forwards the glove ROS2 topics to `/tmp/r1_glove_state.json`.

### 4.6 Vendored Asset Attribution

The following files are vendored from Unitree's official open-source repositories so this repo stays self-contained:

- `urdf/r1_a5.urdf` (with its 14 meshes in `urdf/meshes/`) is copied as-is from [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate), Unitree's official XR/VR teleoperation project. You do **not** need to clone xr_teleoperate — the model is already bundled here. The teleop IK modules load it through `ik_urdf` in `config/paths.yaml` to compute R1 A5 arm kinematics: `src/retargeting/arm_ik.py` (real-robot solver) and `src/retargeting/arm_ik_official.py` (sim solver, CasADi); their original scripts `r1_a5_ik.py` (Pinocchio, cache builder) and `r1_a5_ik_official.py` (CasADi) are kept in `scripts/GHand-R1-sim/`. Only clone the official repo if you want to modify the robot model or read the original project.
- `scripts/GHand-R1-real/r1_a5_ik_xr.py` is adapted from [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate)'s `teleop/robot_control/robot_arm_ik.py` — the official `R1_A5_ArmIK` dual-arm solver (CasADi + IPOPT, URDF joint bounds, weighted moving-average filtering). The upstream `pinocchio.casadi` symbolic FK is replaced with an equivalent pure-CasADi FK (verified to 1e-15 against Pinocchio) to fit the ROS Humble Pinocchio build. The cleaned copy lives in `src/retargeting/arm_ik.py` (with the `pico_mapping.py` wrapper), which the real-robot GUI uses for PICO teleop; the original script stays in `scripts/GHand-R1-real/`.
- `scripts/GHand-R1-real/r1_arm_json_bridge.cpp` comes from [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2) (`example/r1/high_level`), Unitree's official SDK for real-robot motion control — this one you do clone and build (§4.2).

All rights remain with the original authors.

## 5. Quick Start

### 5.1 Simulation Teleop (Isaac Lab)

Terminal 1 — simulation:

```bash
conda activate isaaclab_stable
python ~/R1Ghand/scripts/GHand-R1-sim/run_r1ghand.py --mode gui
```

Terminal 2 — PICO bridge (see §4.4 for prerequisites):

```bash
cd ~/R1Ghand/scripts && ./run_pico_dual_bridge.sh
```

Terminal 3 — teleop translation into the sim:

```bash
source /opt/ros/humble/setup.bash
python3 ~/R1Ghand/scripts/GHand-R1-sim/pico_sim_teleop.py
```

### 5.2 Real-Robot Teleop (R1 A5)

One-time: build the C++ bridges (§4.2) and connect the robot over Ethernet.

Terminal 1 — PICO bridge:

```bash
cd ~/R1Ghand/scripts && ./run_pico_dual_bridge.sh
```

Terminal 2 — SHM ↔ DDS bridge (replace the interface name with yours, see FAQ §9.2):

```bash
cd ~/R1Ghand/scripts/GHand-R1-real
LD_LIBRARY_PATH=~/unitree_sdk2/thirdparty/lib/x86_64 ./r1_arm_json_bridge enx00e01b262837
```

Terminal 3 — teleop GUI (arms + both hands):

```bash
source /opt/ros/humble/setup.bash
python3 ~/R1Ghand/scripts/GHand-R1-real/control_r1ghand_gui_direct.py
```

The GUI connects to the EtherCAT adapter (default `eno1`) for the hands and to the shared memory for the arms. Enable the PICO feed in the GUI and the robot follows the headset.

## 6. Simulation Details

- `run_r1ghand.py --mode gui` runs a 240 Hz physics loop (Isaac Sim 5.1.0 / Isaac Lab 2.3.2) with position-PID actuation for all joints. Stiffness/damping, friction, DIP coupling (0.67) and table/grasp parameters are all in `config/physics.yaml`.
- Control exchange is file-based IPC: `tmp/r1ghand_control.json` (in) and `tmp/r1ghand_state.json` (out), written atomically (`.tmp` + `os.replace`). `pico_sim_teleop.py` reads `/tmp/r1_pico_state.json` and writes the control file; it also replays recordings.
- IK: `src/retargeting/arm_ik.py` is the real-robot dual-arm solver used by the GUI's PICO teleop (cleaned copy of the vendored `R1_A5_ArmIK`, caches to `scripts/GHand-R1-real/r1_a5_ik_xr_cache.pkl`); `src/retargeting/arm_ik_official.py` is the sim solver with elbow-reference guidance, used by `pico_sim_teleop.py` (CasADi + IPOPT, caches to `scripts/GHand-R1-sim/r1_a5_ik_cache.pkl` / `scripts/GHand-R1-sim/r1_a5_ik_casadi_cache.pkl*`); `r1_a5_ik.py` is the legacy Pinocchio damped least-squares solver that builds the model cache. The original scripts (`r1_a5_ik_official.py` in `scripts/GHand-R1-sim/`, `r1_a5_ik_xr.py` in `scripts/GHand-R1-real/`) are kept as reference. All solvers use `urdf/r1_a5.urdf` and need `source /opt/ros/humble/setup.bash` for their self-tests.
- Regenerating assets (scripts in `scripts/GHand-R1-sim/`): `build_r1ghand_urdf.py` builds `urdf/R1Ghand.urdf` (hand mount transforms are constants at the top of the script: left xyz=(0,0,0) rpy=(0,1.5708,0), right xyz=(0,0,0) rpy=(0,-1.5708,3.14159)); `convert_to_usd.py` converts the URDF into USD; `build_r1ghand_mjcf.py` builds `mjcf/R1Ghand.xml`; `diagnose_usd.py` checks the USD scene. `usd/v2/R1Ghand.usda` is the shipped scene asset.
- Recordings: the GUI's PICO teleop tab records real sessions to `recordings/real/pico_rec_*.jsonl`; `scripts/GHand-R1-sim/convert_recording_to_sim.py` converts single-JSON real recordings (`joint_names`/`frames`/`period`, e.g. an early `out.json`) into sim replay files under `recordings/sim/`. `recordings/` is gitignored.

## 7. Real-Robot Details

### 7.1 Architecture

```
PICO 4 headset ──WiFi──> RoboticsServiceProcess (:63901)
                              │ stdout
                              ▼
                     src/pico/reader.py ──> /tmp/r1_pico_state.json
                              │
                              ▼
           control_r1ghand_gui_direct.py (Tkinter GUI)
              │                           │
              │ /dev/shm                  │ pysoem EtherCAT
              ▼                           ▼
   /r1ghand_bridge_shm          GHand5 left (slave 0) + right (slave 1)
              │                           shared master
              ▼
   r1_arm_json_bridge (C++, unitree_sdk2)
              │ DDS
              ▼
   rt/lowcmd @ 500 Hz ──> Unitree R1 A5 upper body
```

### 7.2 Shared-Memory Protocol

- Command: `/r1ghand_bridge_shm`, 64 bytes: `struct.pack('ii' + 'f'*13, active, write_counter, *13 floats)`. `active`: 0 = hold, 1 = move, 2 = teach/limp (kp = kd = 0). Joint order per §3.3.
- State: `/r1ghand_bridge_state`, 52 bytes: 13 floats in the same order (fed from the robot's lowstate).
- The GUI writes the command segment, the C++ bridge consumes it and publishes DDS; the bridge also writes the state segment for the GUI's feedback display.

### 7.3 DDS Bridge

`r1_arm_json_bridge` publishes `rt/lowcmd` at 500 Hz and subscribes `rt/lowstate`. On start it requests Unitree's Release motion-control service, which is required before lowcmd takes effect. Built by `scripts/GHand-R1-real/build_r1_bridges.sh`.

### 7.4 Hands (EtherCAT)

`scripts/GHand-R1-real/hand_hardware.py` implements the dual-hand driver: one `pysoem.Master` opens the adapter (default `eno1`, selectable in the GUI and persisted to `config/r1ghand_hw.json`), left hand at slave index 0, right at slave index 1. Joint command mapping and hardware limits come from `config/hardware.yaml`.

### 7.5 Auxiliary Bridges

- `glove_state_bridge.py` — subscribes to the glove gateway's ROS2 topics (`/io_teleop/ghand5/joint_cmd_finger_left|right`) and writes `/tmp/r1_glove_state.json` for the GUI. Launch with `scripts/GHand-R1-real/run_glove.sh` (§4.5).

## 8. Config Files

| File | Contents |
|---|---|
| `config/paths.yaml` | Package resources, runtime file paths, external SDK locations (`~/unitree_sdk2`, `~/GHand-Python-SDK`, MANUS teleop binary) |
| `config/hardware.yaml` | EtherCAT adapter/slave offset, GHand5 joint ids and limits, TPDO sizes, SHM names/sizes/layout |
| `config/teleop.yaml` | Pico PC/headset IPs, port, grip thresholds, timeout; MANUS teleop paths |
| `config/physics.yaml` | Sim gains, friction, DIP coupling, smoothing, solver settings, table, grasp speed/tolerance |
| `config/ik.yaml` | IK gains, soft limits, deadzones, arm-length ratios, waist-yaw limit |
| `config/assets.yaml` | Joint name tables, glove mirror/alias maps, scene placement |
| `config/r1_poses.yaml` | Pose data (kept as-is, exposed by the loader) |
| `config/r1ghand_hw.json` | Runtime-written persistence for the GUI adapter selection |

Runtime file protocol (not config, documented for interop): `tmp/r1ghand_control.json`, `tmp/r1ghand_state.json`, `tmp/r1ghand_object_ctrl.json`, `tmp/r1ghand_object_state.json`, `/tmp/r1_pico_state.json`, `/tmp/r1_glove_state.json`.

## 9. FAQ

**9.1 How do I change IPs or ports without touching code?**
All teleop values live in `config/teleop.yaml`; the shell launchers additionally honor `PICO_PC_IP` / `PICO_SERVICE_PORT` / `GATEWAY_PORT` environment variables (§4.4). The C++ bridges take the network interface as a command-line argument.

**9.2 The bridge complains about the network interface `enx00e01b262837`.**
That name is machine-specific. List your interfaces with `ip link` and pass your robot-facing interface name to `r1_arm_json_bridge` instead. The EtherCAT adapter for the hands is likewise selectable in the GUI.

**9.3 Why patch the GHand SDK?**
The stock `EthercatClient` owns its `pysoem.Master` and targets slave 0 only. The patch adds `slave_index` and `shared_master` parameters so both hands share one master on one adapter, which this repo relies on.

**9.4 Why is the glove gateway not in the repo?**
`ghand-io` is a ~700 MB external dependency and glove teleop is an optional feature. The repo therefore gitignores `external/` and documents the integration in §4.5; all other scenarios work without it.

**9.5 How do I regenerate the USD/MJCF assets?**
`scripts/GHand-R1-sim/build_r1ghand_urdf.py` → `scripts/GHand-R1-sim/convert_to_usd.py` (in the Isaac environment) → `usd/v2/R1Ghand.usda`; `scripts/GHand-R1-sim/build_r1ghand_mjcf.py` → `mjcf/R1Ghand.xml`. Old USD versions and recordings are gitignored by design.

**9.6 What are the `.pkl` / `.casadi` files in `scripts/GHand-R1-real/` / `scripts/GHand-R1-sim/`?**
IK caches, generated on first solver run and gitignored. Delete freely; they rebuild automatically.

## 10. Code Style

1. **Single responsibility** — one function does one thing and stays under 50 lines; longer functions are split into helpers.
2. **Nesting** — at most 3 levels of nesting; deeper logic is extracted into functions.
3. **Module structure** — modules are split by business domain and interact through function calls. Reusable logic lives in `src/` (each module independently importable and unit-testable); entry scripts in `scripts/GHand-R1-real/` (real robot) and `scripts/GHand-R1-sim/` (simulation) call into it. Original copies of migrated modules are kept in those folders as reference and are no longer imported.
4. **Naming** — snake_case for functions/variables, PascalCase for classes, UPPER_CASE for constants; no meaningless names.
5. **Formatting & comments** — 4-space indentation, line width ≤120, two blank lines between top-level functions. Comments explain only *why* (motivation, constraints, pitfalls), never restate what the code obviously does; docstrings summarize module/class purpose.
6. **Entry isolation** — every script has an `if __name__ == "__main__":` guard so modules stay importable for tests.
7. **Parameter decoupling** — no hard-coded absolute paths, IPs or magic numbers in source. Everything lives in `config/*.yaml` (shell scripts use `${VAR:-default}` environment patterns; the C++ bridges keep their protocol constants inline by design — the SHM layout is documented in §3.3/§7.2 and must stay in sync with `config/hardware.yaml`).
8. **Per-iteration exception handling** — operations inside loops are wrapped in try/except so one bad frame/reading doesn't kill the loop.

**Config loading preamble** — scripts load configuration with the standard preamble:

```python
from pathlib import Path
import sys

PACKAGE_ROOT = Path(__file__).resolve().parents[2]   # entry scripts live in scripts/GHand-R1-*/
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config

CONFIG = load_config()
```

**Python compatibility** — type annotations, `from __future__ import annotations`, and dual Python compatibility (3.10 with ROS2 Humble for the GUI, 3.11 in the Isaac Lab conda env for simulation).
