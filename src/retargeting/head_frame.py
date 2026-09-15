#!/usr/bin/env python3
"""把 PICO 手柄位姿从 play space 换到"头显参考系"。

PICO 上报的手柄位姿位于 play space，它的 yaw 在开机/重定位那一刻就被冻住了。
直接用 play space 做增量映射，意味着"前 / 右 / 上"的含义被绑死在开机朝向：
操作者原地转身后，同样的手腕 roll 会落到完全不同的机器人轴上。

把头显的位置和姿态作为参考系，手柄位姿变成：

    p_rel = R(head)^T @ (p_ctrl - p_head)
    q_rel = conj(q_head) ⊗ q_ctrl

这样"相对身体"的手部动作在头显系里是常量，与操作者朝向、站位无关。

头显数据缺失时退回原始 play space 位姿，行为与改动前一致。
"""

from __future__ import annotations

import numpy as np


def quat_conjugate(q):
    return [-q[0], -q[1], -q[2], q[3]]


def quat_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]


def quat_to_matrix(q) -> np.ndarray:
    """xyzw 四元数 -> body 到 world 的旋转矩阵。"""
    x, y, z, w = [float(c) for c in q]
    n = np.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def _usable_pos(value) -> bool:
    return (value is not None and len(value) >= 3
            and all(np.isfinite(float(c)) for c in value[:3]))


def _usable_quat(value) -> bool:
    if value is None or len(value) < 4:
        return False
    if not all(np.isfinite(float(c)) for c in value[:4]):
        return False
    return float(np.linalg.norm([float(c) for c in value[:4]])) > 1e-8


def controller_in_head_frame(head_pos, head_quat, ctrl_pos, ctrl_quat):
    """返回手柄位姿在头显系下的 (p_rel, q_rel)。

    头显位置或姿态任一不可用，就原样返回 play space 手柄位姿
    （此时映射退化为改动前的行为）。
    """
    ctrl_p = np.array([float(c) for c in ctrl_pos[:3]])
    ctrl_q = [float(c) for c in ctrl_quat[:4]]

    if not _usable_pos(head_pos) or not _usable_quat(head_quat):
        return ctrl_p, ctrl_q

    head_p = np.array([float(c) for c in head_pos[:3]])
    head_q = [float(c) for c in head_quat[:4]]

    p_rel = quat_to_matrix(head_q).T @ (ctrl_p - head_p)
    q_rel = quat_multiply(quat_conjugate(head_q), ctrl_q)

    norm = float(np.linalg.norm(q_rel))
    if norm < 1e-8:
        return ctrl_p, ctrl_q
    return p_rel, [c / norm for c in q_rel]
