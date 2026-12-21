# GHand-R1

**English** | [简体中文](README.zh.md)

Control the arms of a Unitree R1 A5 with PICO 4 controllers and operate two GHand5 dexterous hands. GHand-R1 includes an Isaac Lab simulation, robot models and a desktop application for physical hardware.

[Simulation](docs/simulation.md) · [Real robot](docs/real_robot.md) · [Robot models](urdf/) · [Troubleshooting](docs/troubleshooting.md)

## Real-world demos

| Automotive headlamp transfer | Two-handed piano performance |
| :---: | :---: |
| [![Robot lifting a headlamp assembly with both hands](demo/GHand5-Headlamp.jpg)](demo/GHand5-Headlamp.mp4) | [![Robot playing a keyboard with both hands](demo/GHand5-Piano.jpg)](demo/GHand5-Piano.mp4) |
| [▶ Watch video (0:27)](demo/GHand5-Headlamp.mp4) | [▶ Watch video (1:24)](demo/GHand5-Piano.mp4) |

## Choose a starting point

| Goal | What you need | Guide |
|---|---|---|
| Inspect or reuse a model | A viewer for the selected format | [URDF](urdf/R1Ghand.urdf) · [MJCF](mjcf/R1Ghand.xml) · [USD](usd/v2/R1Ghand.usda) |
| Load the simulation | NVIDIA GPU, Isaac Sim 5.1.0, Isaac Lab 2.3.2 | [Open the scene](docs/simulation.md) |
| Teleoperate, record and replay in simulation | Simulation environment, PICO 4 and PC service, ROS 2 Humble | [Set up tracking](docs/simulation.md) |
| Control the physical robot | R1 A5, two GHand5 hands, DDS and EtherCAT interfaces, hardware SDKs, PICO 4 and PC service | [Hardware setup](docs/real_robot.md) |

## Related repositories

| Project | Purpose | Repository |
|---|---|---|
| GHand Python SDK | Connect to GHand devices, send commands and read feedback | [GitHub](https://github.com/gli-sdk/GHand-Python-SDK) · [Gitee](https://gitee.com/glitech/GHand-Python-SDK) |
| GHand Assets | Download GHand models in URDF, MJCF and USD formats with their meshes | [GitHub](https://github.com/gli-sdk/GHand-Assets) · [Gitee](https://gitee.com/glitech/ghand-assets) |

## Quick start

The commands below assume Ubuntu 22.04 and a checkout at `~/ghand_r1`. Keep the model directories together so relative mesh references resolve.

On the GitHub repository page, select **Code → HTTPS** and copy the URL. Paste it when prompted below.

```bash
read -rp "GitHub HTTPS URL: " REPO_URL
git clone "$REPO_URL" ~/ghand_r1
cd ~/ghand_r1
```

### Preview the simulation

With the [Python 3.11 simulation environment](docs/simulation.md) installed, run the following from the repository root. No headset or robot is required.

```bash
conda activate isaaclab_stable
mkdir -p tmp
python scripts/GHand-R1-sim/run_r1ghand.py --mode gui
```

You should see the R1 upper body and both GHand5 hands. To move the arms, follow the [controller setup](docs/simulation.md) in a separate terminal using system Python 3.10.

### Run on hardware

The [hardware guide](docs/real_robot.md) covers the Unitree DDS bridge, the shared EtherCAT master and the control GUI. This workflow runs independently of Isaac Lab.

> **Safety** — Starting the DDS bridge can transfer motion control to this application. Check the emergency stop and clear the robot’s workspace before starting the bridge.

## Repository and documentation

- [scripts/](scripts/) — [Simulation](scripts/GHand-R1-sim/) and [hardware](scripts/GHand-R1-real/) entry points.
- [src/](src/) — PICO input, pose mapping and inverse kinematics. See the [control architecture](docs/architecture.md).
- [config/](config/) — [Network and simulation settings](docs/configuration.md), [joint limits and hardware mappings](docs/hardware.md).

## Contributing

We welcome bug reports and feature requests through GitHub Issues and code contributions through pull requests.

When reporting a bug, include your environment, steps to reproduce the issue and relevant logs.

With Git, Bash, Python 3.10+ and PyYAML installed, run `python3 scripts/check_offline.py` to check syntax, configuration, mesh paths and local documentation links without hardware.

## Contact

For product inquiries and partnerships, email [info@glitech.com](mailto:info@glitech.com).

## Credits and license

The R1 A5 model, meshes and arm IK implementation draw on Unitree’s [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate). The DDS bridge is based on [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2). Hand control uses the [GHand Python SDK](https://github.com/gli-sdk/GHand-Python-SDK).

GHand-R1 is distributed under the [Apache License 2.0](LICENSE). Third-party code and assets retain their respective licenses. See [third-party notices and pending permissions](THIRD_PARTY_NOTICES.md).
