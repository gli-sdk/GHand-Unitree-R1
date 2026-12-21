# R1 A5 and dual GHand5 setup

[Home](../README.md) · [Hardware reference](hardware.md) · [Troubleshooting](troubleshooting.md)

> **Before starting the DDS bridge**, follow the robot manufacturer's startup and emergency stop procedures. The bridge requests release of the motion controller and publishes low-level commands. Clear the workspace, check the emergency stop and ensure no other process is commanding the robot.

## 1. Prepare the PC

Use Ubuntu 22.04 x86_64 with ROS 2 Humble and system Python 3.10. The bridge links the SDK’s bundled x86_64 archive directly. Hardware control does not require Isaac Lab.

```bash
sudo apt install build-essential git python3-dev python3-tk python3-pip ros-humble-pinocchio
source /opt/ros/humble/setup.bash
python3 -m pip install --user -r ~/ghand_r1/requirements/real_robot.txt
python3 -c "import tkinter, pysoem, casadi, pinocchio, yaml"
git clone https://github.com/unitreerobotics/unitree_sdk2.git ~/unitree_sdk2
git -C ~/unitree_sdk2 checkout --detach b7fec6020eb93d4c059a6edf19905e12a75a8d3d
cd ~/ghand_r1
./scripts/GHand-R1-real/build_r1_bridges.sh ~/unitree_sdk2
```

Check for `[OK] r1_arm_json_bridge`. The script builds one executable next to the C++ source.

## 2. Configure the hand SDK

Use GHand Python SDK V2.0.1 with the supplied patch, which also adapts the SDK to the collision library’s `CollisionClient` API. The commands below assume a fresh checkout. For an existing SDK, configure its source directory in [paths.yaml](../config/paths.yaml) and skip the patch if shared master support is already present.

```bash
git clone --branch V2.0.1 https://github.com/gli-sdk/GHand-Python-SDK.git ~/GHand-Python-SDK-V2.0.1
cd ~/GHand-Python-SDK-V2.0.1
git checkout --detach f5e7015a87c2a8081574e405e6ce4a3a6a125635
patch_file=~/ghand_r1/scripts/GHand-R1-real/sdk_slave_index.patch
git apply --check "$patch_file" && git apply "$patch_file"
PYTHONPATH="$PWD/src" python3 -c 'import inspect, ghand; from ghand.comm.ethercat_client import EthercatClient; print(ghand.__file__); inspect.signature(EthercatClient).bind(slave_index=0, shared_master=None)'
```

## 3. Start the three processes

1. Start the [PICO bridge](configuration.md) and verify live controller data.
2. In a second terminal, identify the interface connected to the R1. Enter its name below after completing the safety checks. Reserve a separate adapter for EtherCAT.

```bash
cd ~/ghand_r1/scripts/GHand-R1-real
ip -br link
read -rp "R1 DDS interface: " R1_IFACE
test -n "$R1_IFACE" && ./r1_arm_json_bridge "$R1_IFACE"
```

3. In a third terminal, launch the GUI with access to the EtherCAT interface.

```bash
source /opt/ros/humble/setup.bash
cd ~/ghand_r1
python3 scripts/GHand-R1-real/control_r1ghand_gui_direct.py
```

Check R1 feedback, select the EtherCAT adapter and confirm left/right identities. Verify the PICO status before enabling **同步真机 R1** (sync to robot) and teleoperation. Do not start another PICO bridge from the GUI. If feedback is stale or movement is unexpected, follow the hardware stop procedure.

## Optional glove gateway

For ROS 2 glove input, place the separately distributed `ghand-io` gateway under `external/ghand-io` and run [run_glove.sh](../scripts/GHand-R1-real/run_glove.sh). [glove_state_bridge.py](../scripts/GHand-R1-real/glove_state_bridge.py) writes `/tmp/r1_glove_state.json`. PICO operation does not require this gateway.
