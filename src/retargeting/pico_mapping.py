#!/usr/bin/env python3


from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config
CONFIG = load_config()

from .arm_ik import R1_A5_ArmIK
from .head_frame import controller_in_head_frame


class PicoR1DualArmIK:
    def __init__(self):
        self._ik = R1_A5_ArmIK()

        self.left_active = False
        self.right_active = False
        self._left_anchor_ee: np.ndarray | None = None
        self._right_anchor_ee: np.ndarray | None = None
        self._left_anchor_pico_pos: list[float] | None = None
        self._left_anchor_pico_quat: list[float] | None = None
        self._right_anchor_pico_pos: list[float] | None = None
        self._right_anchor_pico_quat: list[float] | None = None

        self._R_pico_to_robot = np.array([
            [0, 0, -1],
            [-1, 0, 0],
            [0, 1, 0],
        ])

        self.pos_gain: float = CONFIG.ik.pos_gain
        self.rot_gain: float = CONFIG.ik.rot_gain
        self.deadzone_pos_m: float = CONFIG.ik.deadzone_pos_m
        self.deadzone_rot_rad: float = CONFIG.ik.deadzone_rot_rad

        self._rot_pitch_yaw_keep: float = CONFIG.ik.rot_pitch_yaw_keep

    @staticmethod
    def _quat_conjugate(q):
        return [-q[0], -q[1], -q[2], q[3]]

    @staticmethod
    def _quat_multiply(a, b):
        ax, ay, az, aw = a
        bx, by, bz, bw = b
        return [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ]

    @staticmethod
    def _quat_to_rotvec(q):
        x, y, z, w = [float(c) for c in q]
        norm = np.sqrt(x * x + y * y + z * z)
        if norm < 1e-10:
            return np.zeros(3)
        angle = 2.0 * np.arctan2(norm, w)
        return np.array([x, y, z]) / norm * angle

    def update(self, current_q_10, pico_state) -> dict:
        result = {"left": None, "right": None}

        target_left = None
        target_right = None

        for side in ("left", "right"):
            ctrl = pico_state.get(side, {})
            if not ctrl.get("tracking_valid"):
                self._deactivate(side)
                continue
            if not ctrl.get("active", False):
                self._deactivate(side)
                continue

            pos = ctrl.get("position")
            quat = ctrl.get("orientation")
            if pos is None or quat is None or len(pos) < 3 or len(quat) < 4:
                self._deactivate(side)
                continue

            # 换到头显参考系，锚点与增量都在该系里计算，
            # 使动作与操作者朝向/站位无关。头显数据缺失时原样返回。
            pos, quat = controller_in_head_frame(
                pico_state.get("head_position"),
                pico_state.get("head_orientation"),
                pos, quat,
            )

            self._ensure_active(side, pos, quat, current_q_10)
            target_se3 = self._compute_target_se3(side, pos, quat)

            if side == "left":
                target_left = target_se3
            else:
                target_right = target_se3

        q_arr = np.array(current_q_10, dtype=float)
        if target_left is None and target_right is None:
            return result
        if target_left is None:
            target_left = self._ik.get_ee_pose(q_arr, "left")
        if target_right is None:
            target_right = self._ik.get_ee_pose(q_arr, "right")

        try:
            sol_q = self._ik.solve_ik(target_left, target_right, q_arr)
            sol_q = np.asarray(sol_q, dtype=float).ravel()
        except Exception:
            sol_q = q_arr.copy()

        clip = float(CONFIG.ik.shoulder_yaw_clip)
        sol_q[2] = float(np.clip(sol_q[2], -clip, clip))
        sol_q[7] = float(np.clip(sol_q[7], -clip, clip))
        elbow_min = float(CONFIG.ik.elbow_lower_limit)
        sol_q[3] = max(sol_q[3], elbow_min)
        sol_q[8] = max(sol_q[8], elbow_min)

        result["left"] = sol_q[:5].tolist()
        result["right"] = sol_q[5:10].tolist()
        return result

    def _compute_target_se3(self, side: str, pico_pos, pico_quat) -> np.ndarray:
        anchor_pos = (self._left_anchor_pico_pos if side == "left"
                      else self._right_anchor_pico_pos)
        anchor_quat = (self._left_anchor_pico_quat if side == "left"
                       else self._right_anchor_pico_quat)
        anchor_ee = (self._left_anchor_ee if side == "left"
                     else self._right_anchor_ee)

        if anchor_pos is None or anchor_quat is None or anchor_ee is None:
            return np.eye(4)

        dp_pico = np.array([
            float(pico_pos[0]) - float(anchor_pos[0]),
            float(pico_pos[1]) - float(anchor_pos[1]),
            float(pico_pos[2]) - float(anchor_pos[2]),
        ])

        aq_conj = self._quat_conjugate(anchor_quat)
        dq = self._quat_multiply(list(pico_quat[:4]), aq_conj)
        dr_pico = self._quat_to_rotvec(dq)

        dp_robot = self._R_pico_to_robot @ dp_pico
        dr_robot = self._R_pico_to_robot @ dr_pico

        for i in range(3):
            if abs(dp_robot[i]) < self.deadzone_pos_m:
                dp_robot[i] = 0.0
            if abs(dr_robot[i]) < self.deadzone_rot_rad:
                dr_robot[i] = 0.0

        scale = CONFIG.ik.delta_scale
        dp_robot = dp_robot * scale * self.pos_gain
        dr_robot = dr_robot * self.rot_gain

        target = anchor_ee.copy()
        target[:3, 3] += dp_robot

        if np.linalg.norm(dr_robot) > 1e-8:
            fwd = anchor_ee[:3, 0]
            fwd = fwd / (np.linalg.norm(fwd) + 1e-12)
            roll_vec = float(dr_robot @ fwd) * fwd
            pitchyaw_vec = (dr_robot - roll_vec) * self._rot_pitch_yaw_keep
            rot_vec = roll_vec + pitchyaw_vec
            if np.linalg.norm(rot_vec) > 1e-8:
                angle = np.linalg.norm(rot_vec)
                axis = rot_vec / angle
                K = np.array([
                    [0, -axis[2], axis[1]],
                    [axis[2], 0, -axis[0]],
                    [-axis[1], axis[0], 0],
                ])
                dR = np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * (K @ K)
                target[:3, :3] = dR @ anchor_ee[:3, :3]

        return target

    def _deactivate(self, side: str):
        if side == "left":
            self.left_active = False
            self._left_anchor_ee = None
            self._left_anchor_pico_pos = None
            self._left_anchor_pico_quat = None
        else:
            self.right_active = False
            self._right_anchor_ee = None
            self._right_anchor_pico_pos = None
            self._right_anchor_pico_quat = None

    def _ensure_active(self, side: str, pos, quat, current_q_10):
        if side == "left":
            if not self.left_active:
                self.left_active = True
                self._left_anchor_pico_pos = list(pos[:3])
                self._left_anchor_pico_quat = list(quat[:4])
                self._left_anchor_ee = self._ik.get_ee_pose(
                    np.array(current_q_10), "left")
        else:
            if not self.right_active:
                self.right_active = True
                self._right_anchor_pico_pos = list(pos[:3])
                self._right_anchor_pico_quat = list(quat[:4])
                self._right_anchor_ee = self._ik.get_ee_pose(
                    np.array(current_q_10), "right")
