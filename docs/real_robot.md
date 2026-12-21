# R1 A5 and dual GHand5 setup

[Home](../README.md) · [Hardware reference](hardware.md) · [Troubleshooting](troubleshooting.md)

> **Before starting the DDS bridge**, follow the robot manufacturer's startup and emergency stop procedures. The bridge requests release of the motion controller and publishes low-level commands. Clear the workspace, check the emergency stop and ensure no other process is commanding the robot.

## 1. Prepare the PC

Use Ubuntu 22.04 x86_64 with ROS 2 Humble and system Python 3.10. The build script uses the x86_64 SDK libraries. Isaac Lab is unnecessary.

```bash
sudo apt install build-essential cmake python3-tk python3-pip ros-humble-pinocchio
source /opt/ros/humble/setup.bash
python3 -m pip install --user numpy pyyaml pysoem casadi
python3 -c "import tkinter, pysoem, casadi, pinocchio, yaml"
git clone https://github.com/unitreerobotics/unitree_sdk2.git ~/unitree_sdk2
cmake -S ~/unitree_sdk2 -B ~/unitree_sdk2/build
cmake --build ~/unitree_sdk2/build
cd ~/ghand_r1
./scripts/GHand-R1-real/build_r1_bridges.sh ~/unitree_sdk2
```

Check for `[OK] r1_arm_json_bridge`. The script builds one executable next to the C++ source.

## 2. Configure the hand SDK

Obtain the [GHand Python SDK](https://github.com/gli-sdk/GHand-Python-SDK) matching the V2.0.2 interface and install its dependencies. Set `sdk.adaptive_grasp_src` in [paths.yaml](../config/paths.yaml) to its `src` directory. The default is `~/GHand-Python-SDK-V2.0.2/src`. Check the imported source and client signature from the SDK directory.

```bash
cd ~/GHand-Python-SDK-V2.0.2
PYTHONPATH="$PWD/src" python3 -c 'import inspect, ghand; from ghand.comm.ethercat_client import EthercatClient; print(ghand.__file__, inspect.signature(EthercatClient))'
```

If the SDK already supports `slave_index` and `shared_master`, skip the patch. For older compatible source trees, check the [patch](../scripts/GHand-R1-real/sdk_slave_index.patch) before applying it. If the check fails, verify the SDK revision before continuing.

```bash
patch_file=~/ghand_r1/scripts/GHand-R1-real/sdk_slave_index.patch
git apply --check "$patch_file" && git apply "$patch_file"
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
