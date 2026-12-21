# Third-party code and assets

The revisions below identify the upstream snapshots checked against this tree. They do not establish the original import date. The project [Apache 2.0 license](LICENSE) covers original project contributions.

| Component | Upstream and scope | License |
|---|---|---|
| R1 A5 and arm IK | [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate/tree/7e5026e4732cf166bcd1210d7958a75575d5fc95). The 13 files in `urdf/meshes` match upstream. The model and IK were adapted for upper-body control. | [Apache 2.0 and upstream credits](licenses/xr_teleoperate.txt) |
| R1 meshes and MJCF | [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco/tree/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d). All 42 files in `meshes/r1` match upstream. The MJCF uses a fixed base and adds two hands. | [BSD 3-Clause](licenses/unitree_mujoco.txt) |
| DDS bridge | [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2/tree/b7fec6020eb93d4c059a6edf19905e12a75a8d3d). The SDK and its bundled libraries are installed separately. | [BSD 3-Clause](licenses/unitree_sdk2.txt) |
| Hand SDK patch | [GHand Python SDK V2.0.1](https://github.com/gli-sdk/GHand-Python-SDK/blob/f5e7015a87c2a8081574e405e6ce4a3a6a125635/LICENSE), Copyright 2026 GLITech. The patch adds shared EtherCAT master and slave selection and updates the collision client. | [Apache 2.0](LICENSE) |

## Rights requiring confirmation

36 of the 38 hand meshes match files in [GHand Assets](https://github.com/gli-sdk/GHand-Assets/tree/fea772d5cbee96f5dd4e011b4008b1c328e13d56). That snapshot has no repository license file. Confirm redistribution terms for both GHand5 models, all hand meshes and derived USD assets with [GLITech](mailto:info@glitech.com) before publication. File matches alone do not grant permission.

The [collision SDK](https://gitee.com/glitech/collision-collisions-detection/tree/731707290301306c869c0898733ab4da3e2a81ca), [PICO software](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/tag/v1.0.0), Isaac Sim and Isaac Lab are separate downloads. Consult each provider's terms before redistributing them.
