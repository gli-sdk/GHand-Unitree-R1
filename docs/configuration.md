# PICO and project settings

[Home](../README.md) · [Simulation](simulation.md) · [Hardware setup](real_robot.md)

## PICO 4

Install the PICO robotics PC service separately. The [launcher](../scripts/run_pico_dual_bridge.sh) expects `ConsoleDemo`, `RoboticsServiceProcess` and `SDK/x64` under `/opt/apps/roboticsservice`. Set `PICO_ROOT` if installed elsewhere.

Connect the headset and PC to the same network. Enter the PC’s Wi-Fi IPv4 address below and use that address for the PC service on the headset. The default service port is 63901.

```bash
cd ~/ghand_r1
ip -4 -br address
read -rp "PC Wi-Fi IPv4: " PICO_PC_IP
export PICO_PC_IP
./scripts/run_pico_dual_bridge.sh
```

Check that `/tmp/r1_pico_state.json` updates as the controllers move. The launcher reads `PICO_PC_IP` and `PICO_SERVICE_PORT` from the environment. Update the PC and headset addresses in [teleop.yaml](../config/teleop.yaml) separately for the GUI. Run only one PICO bridge.

## Configuration files

| File | Settings |
|---|---|
| [paths.yaml](../config/paths.yaml) | Models, SDK source, caches and runtime files |
| [hardware.yaml](../config/hardware.yaml) | EtherCAT adapter, slave offset, joint limits and shared memory |
| [teleop.yaml](../config/teleop.yaml) | Network settings, grip thresholds and timeouts |
| [physics.yaml](../config/physics.yaml) | Simulation gains, friction, finger coupling and grasp parameters |
| [ik.yaml](../config/ik.yaml) | Inverse kinematics, dead zones and motion scaling |
| [assets.yaml](../config/assets.yaml) | Joint names and scene placement |
| [r1_poses.yaml](../config/r1_poses.yaml) | Preset poses |

The GUI saves adapter selection in `config/r1ghand_hw.json`. Restart the affected process after editing YAML.
