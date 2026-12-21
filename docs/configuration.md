# PICO and project settings

[Home](../README.md) · [Simulation](simulation.md) · [Hardware setup](real_robot.md)

Start each new terminal in the repository root.

## PICO 4

[Download the Ubuntu 22.04 amd64 package](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/tag/v1.0.0). Check that ConsoleDemo is executable after installation.

```bash
sudo apt install ./XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb
test -x /opt/apps/roboticsservice/ConsoleDemo || sudo chmod +x /opt/apps/roboticsservice/ConsoleDemo
```

The [launcher](../scripts/run_pico_dual_bridge.sh) expects `ConsoleDemo`, `RoboticsServiceProcess` and `SDK/x64` under `/opt/apps/roboticsservice`. Set `PICO_ROOT` if installed elsewhere.

Connect the headset and PC to the same network. Enter the PC’s Wi-Fi IPv4 address below and use that address for the PC service on the headset. The default service port is 63901.

```bash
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

For the optional `ghand-io` gateway and GHand Viewer, contact the [project team](mailto:info@glitech.com) about availability. Set the viewer executable and its matching URDFs under `manus` in `teleop.yaml`. Relative paths start at the repository root. PICO teleoperation needs neither tool.
