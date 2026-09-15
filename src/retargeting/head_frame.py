#!/usr/bin/env python3
"""把 PICO 手柄位姿从 play space 换到"身体水平参考系"。

PICO 上报的手柄位姿位于 play space，它的 yaw 在开机/重定位那一刻就被冻住了。
直接用 play space 做增量映射，意味着"前 / 右 / 上"的含义被绑死在开机朝向：
操作者原地转身后，同样的手腕 roll 会落到完全不同的机器人轴上。

头显（戴头上或胸挂）给出身体朝向。这里只取其 yaw，丢弃 pitch/roll，
上轴固定为重力（play space +y），得到只随身体转身/走动而动的水平参考系：

    R_body = R_yaw(head_quat)         # 仅 yaw，设备约定(x右/y上/z后)不变
    p_rel  = R_body.T @ (p_ctrl - p_head_lp)
    q_rel  = conj(q_body) ⊗ q_ctrl

yaw 与 p_head 各自过一阶低通（yaw 按 ±π 回绕处理），滤掉胸挂的呼吸/挥臂
晃动与头显摆动。参考系一旦建立就保持连续：头显数据短暂缺失时冻结沿用
上次有效帧，绝不中途退回 play space（避免锚点所在参考系与增量参考系
不一致造成的跳变）。yaw 或 p_head 发生跳变（SLAM 重定位、头显俯仰翻越
90°、头显首次上线）时递增 frame_generation，调用方发现锚点记录的代数
与当前不一致就放弃旧锚点、下一帧按新参考系重新锚定。只有自始至终都
没有有效头显数据时才退回 play space 原始位姿。
"""

from __future__ import annotations

import math

import numpy as np


_HEAD_POS_ALPHA = 0.3        # p_head 一阶低通系数，越小越平滑、响应越滞后
_YAW_ALPHA = 0.3             # yaw 一阶低通系数（wrap-aware）
_HEAD_POS_JUMP_M = 0.10      # p_head 单帧跳变超过此值视为重定位，重新锚定
_YAW_JUMP_RAD = math.radians(60)  # yaw 单帧跳变超过此值视为参考系不连续，重新锚定
# （真实转身每帧 ~0.1 rad 远小于此，SLAM 跳变/瞬间转身会被快照+重锚）

_yaw_filtered: float | None = None
_head_pos_filtered: np.ndarray | None = None
_head_raw_prev: np.ndarray | None = None
_last_yaw_frame: tuple[np.ndarray, list[float]] | None = None
_frame_generation = 0       # 参考系不连续（首次上线/跳变）时 +1


def frame_generation() -> int:
    """参考系代数。调用方在锚点里记录捕获时的代数，不一致说明参考系
    已不连续（头显首次上线/重定位），需要重新锚定。"""
    return _frame_generation


def _wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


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


def _rel_pose(R_body, q_body, head_p, ctrl_p, ctrl_q):
    """在给定参考系下计算手柄相对位姿 (p_rel, q_rel)。"""
    p_rel = R_body.T @ (ctrl_p - head_p)
    q_rel = quat_multiply(quat_conjugate(q_body), ctrl_q)
    norm = float(np.linalg.norm(q_rel))
    if norm < 1e-8:
        return ctrl_p, ctrl_q
    return p_rel, [c / norm for c in q_rel]


def controller_in_head_frame(head_pos, head_quat, ctrl_pos, ctrl_quat):
    """返回手柄位姿在身体水平参考系下的 (p_rel, q_rel)。

    头显数据不可用且从未建立过有效参考系时，退回 play space 原始位姿；
    已有有效参考系时冻结沿用，保持参考系连续。参考系不连续（头显首次
    上线、重定位跳变、yaw 突变）时 frame_generation() 会递增，调用方
    据此放弃旧锚点。
    """
    global _yaw_filtered, _head_pos_filtered, _head_raw_prev, _last_yaw_frame
    global _frame_generation
    ctrl_p = np.array([float(c) for c in ctrl_pos[:3]])
    ctrl_q = [float(c) for c in ctrl_quat[:4]]

    head_ok = _usable_pos(head_pos) and _usable_quat(head_quat)
    if not head_ok:
        if _last_yaw_frame is None:
            return ctrl_p, ctrl_q
        # 冻结：沿用上次有效参考系，短暂丢失/闪烁不改变参考系
        return _rel_pose(_last_yaw_frame[0], _last_yaw_frame[1],
                         _head_pos_filtered, ctrl_p, ctrl_q)

    head_p = np.array([float(c) for c in head_pos[:3]])
    if _last_yaw_frame is None:
        _frame_generation += 1     # 参考系首次建立，旧锚点作废

    # yaw 提取：yaw = atan2(R[0,2], R[2,2])（四元数直接公式，胸挂任意俯仰
    # 下都有定义，无水平投影退化区）
    R_h = quat_to_matrix(head_quat)
    yaw = math.atan2(float(R_h[0, 2]), float(R_h[2, 2]))

    if _yaw_filtered is None:
        _yaw_filtered = yaw
    else:
        diff = _wrap_pi(yaw - _yaw_filtered)
        if abs(diff) > _YAW_JUMP_RAD:
            _frame_generation += 1  # yaw 突变（重定位/俯仰翻越 90°）
            _yaw_filtered = yaw
        else:
            _yaw_filtered = _wrap_pi(_yaw_filtered + _YAW_ALPHA * diff)
    yaw_f = _yaw_filtered

    # p_head 低通 + 跳变检测
    if _head_pos_filtered is None or _head_raw_prev is None:
        _head_pos_filtered = head_p
    elif float(np.linalg.norm(head_p - _head_raw_prev)) > _HEAD_POS_JUMP_M:
        _frame_generation += 1      # 位置跳变（SLAM 重定位）
        _head_pos_filtered = head_p
    else:
        _head_pos_filtered = (_HEAD_POS_ALPHA * head_p
                              + (1.0 - _HEAD_POS_ALPHA) * _head_pos_filtered)
    _head_raw_prev = head_p

    cy, sy = math.cos(yaw_f), math.sin(yaw_f)
    R_body = np.array([
        [cy, 0.0, sy],
        [0.0, 1.0, 0.0],
        [-sy, 0.0, cy],
    ])
    q_body = [0.0, math.sin(yaw_f / 2.0), 0.0, math.cos(yaw_f / 2.0)]
    _last_yaw_frame = (R_body, q_body)

    return _rel_pose(R_body, q_body, _head_pos_filtered, ctrl_p, ctrl_q)
