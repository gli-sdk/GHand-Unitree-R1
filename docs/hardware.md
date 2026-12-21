# Hardware reference

[Home](../README.md) · [Control architecture](architecture.md)

The tables cover three different mappings, in order.

1. R1 upper-body model limits in radians, including both waist axes.
2. GHand5 joint IDs and limits in degrees for one hand. The same IDs apply to both hands.
3. The 13 command slots shared by the GUI and DDS bridge. These include head pitch and yaw and only one waist axis (yaw).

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

| Joint | GHand ID | Range (deg) | Joint | GHand ID | Range (deg) |
|---|---|---|---|---|---|
| thumb_mcp | 1 | [0, 66] | middle_pip | 10 | [0, 90] |
| thumb_tmc_fe | 2 | [0, 50] | middle_mcp | 11 | [0, 90] |
| thumb_tmc_aa | 3 | [20, 90] | ring_pip | 13 | [0, 90] |
| thumb_tmc_ps | 4 | [-10, 60] | ring_mcp | 14 | [0, 90] |
| index_pip | 6 | [0, 80] | little_pip | 16 | [0, 74] |
| index_mcp | 7 | [0, 90] | little_mcp | 17 | [0, 90] |
| ff_mcp_aa | 8 | [-10, 10] | | | |

| Index | Joint | Index | Joint |
|---|---|---|---|
| 0 | left_shoulder_pitch | 7 | right_shoulder_yaw |
| 1 | left_shoulder_roll | 8 | right_elbow |
| 2 | left_shoulder_yaw | 9 | right_wrist_roll |
| 3 | left_elbow | 10 | head_pitch |
| 4 | left_wrist_roll | 11 | head_yaw |
| 5 | right_shoulder_pitch | 12 | waist_yaw |
| 6 | right_shoulder_roll | | |

## EtherCAT

[hand_hardware.py](../scripts/GHand-R1-real/hand_hardware.py) scans for hand devices. With two matches, the first is assigned to the left and the second to the right. With one match, select the connected side in the GUI. Check the identity reported by the device before sending commands.

Fallback indices are `slave_offset` and `slave_offset + 1`. [hardware.yaml](../config/hardware.yaml) lists the recognized TPDO input sizes (636, 642, 666 and 708 bytes), joint aliases and limits.
