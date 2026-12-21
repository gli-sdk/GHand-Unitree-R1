# 控制架构

[首页](../README.zh.md) · [关节顺序](hardware.zh.md)

```text
PICO 4 → ConsoleDemo → src/pico/reader.py → /tmp/r1_pico_state.json
  ├─ pico_sim_teleop.py → tmp/r1ghand_control.json → Isaac Lab
  └─ control_r1ghand_gui_direct.py
       ├─ POSIX SHM ↔ r1_arm_json_bridge ↔ DDS ↔ R1 A5
       └─ hand_hardware.py ↔ EtherCAT ↔ GHand5 × 2
```

## 仿真

[arm_ik_official.py](../src/retargeting/arm_ik_official.py) 使用 CasADi 和 Pinocchio 模型缓存求解双臂目标。仿真器将反馈写入 `tmp/r1ghand_state.json`。物体控制与反馈使用 `tmp/r1ghand_object_ctrl.json` 和 `tmp/r1ghand_object_state.json`。这些路径相对于仓库根目录，PICO 状态则位于系统的 `/tmp`。

## 实机

[arm_ik.py](../src/retargeting/arm_ik.py) 使用 [R1 A5 模型](../urdf/r1_a5.urdf)求解关节目标。[DDS 桥](../scripts/GHand-R1-real/r1_arm_json_bridge.cpp) 发布 `rt/lowcmd` 并订阅 `rt/lowstate`。双手共用一个 EtherCAT 主站。

| 共享内存 | 布局 |
|---|---|
| `/r1ghand_bridge_shm` | 两个 int32（模式、写入计数）和 13 个 float32 目标值。字段合计 60 字节，GUI 配置为 64 字节。 |
| `/r1ghand_bridge_state` | 176 字节。位置、速度、力矩各 13 个浮点数，随后是 4 字节填充、时间戳和序号。 |
| `/r1ghand_bridge_diag` | 8 字节头部和 35 个电机槽位，每槽 16 字节。 |
| `/r1ghand_bridge_headoff` | 两个 float32 头部零点偏移，桥启动时清零。 |

指令模式为保持（0）、运动（1）和松弛（2）。修改字段顺序或大小时需同步核对 [hardware.yaml](../config/hardware.yaml)、GUI 与桥接程序。
