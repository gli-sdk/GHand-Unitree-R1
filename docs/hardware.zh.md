# 硬件与关节

[首页](../README.zh.md) · [控制架构](architecture.zh.md)

以下三张表分别使用不同的编号和单位。

1. R1 上半身模型的关节范围以弧度表示，包含两个腰部轴。
2. GHand5 单手的关节 ID 和角度范围以度表示，左右手使用相同的 ID。
3. GUI 与 DDS 桥共用的 13 个指令槽位，包含头部俯仰、偏航和腰部偏航，不含腰部横滚。

| 电机 | 轴 | 范围（rad） | 峰值力矩（N·m） |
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

| 关节 | GHand ID | 范围（deg） | 关节 | GHand ID | 范围（deg） |
|---|---|---|---|---|---|
| thumb_mcp | 1 | [0, 66] | middle_pip | 10 | [0, 90] |
| thumb_tmc_fe | 2 | [0, 50] | middle_mcp | 11 | [0, 90] |
| thumb_tmc_aa | 3 | [20, 90] | ring_pip | 13 | [0, 90] |
| thumb_tmc_ps | 4 | [-10, 60] | ring_mcp | 14 | [0, 90] |
| index_pip | 6 | [0, 80] | little_pip | 16 | [0, 74] |
| index_mcp | 7 | [0, 90] | little_mcp | 17 | [0, 90] |
| ff_mcp_aa | 8 | [-10, 10] | | | |

| 索引 | 关节 | 索引 | 关节 |
|---|---|---|---|
| 0 | left_shoulder_pitch | 7 | right_shoulder_yaw |
| 1 | left_shoulder_roll | 8 | right_elbow |
| 2 | left_shoulder_yaw | 9 | right_wrist_roll |
| 3 | left_elbow | 10 | head_pitch |
| 4 | left_wrist_roll | 11 | head_yaw |
| 5 | right_shoulder_pitch | 12 | waist_yaw |
| 6 | right_shoulder_roll | | |

## EtherCAT

[手部驱动](../scripts/GHand-R1-real/hand_hardware.py)扫描总线后，将匹配到的前两只手依次分配给左手和右手。只检测到一只时，在 GUI 中选择实际连接的一侧。发送指令前核对设备上报的左右手身份。

未匹配时，左右手回退索引分别为 `slave_offset` 和 `slave_offset + 1`。[hardware.yaml](../config/hardware.yaml) 列出了可识别的 TPDO 输入长度（636、642、666、708 字节）、关节别名和限位。
