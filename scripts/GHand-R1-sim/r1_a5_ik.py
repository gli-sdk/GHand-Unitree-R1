#!/usr/bin/env python3


from __future__ import annotations

import os
import pickle
import sys
import time
from pathlib import Path
from typing import Optional

import numpy as np

import pinocchio as pin

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config
CONFIG = load_config()


_URDF_DIR = CONFIG.paths.package.ik_urdf_dir
_URDF_PATH = CONFIG.paths.package.ik_urdf
_CACHE_PATH = CONFIG.paths.package.ik_cache


_LOCKED_JOINTS = [
    "waist_yaw_joint",
    "head_pitch_joint",
    "head_yaw_joint",
]


_ARM10_JOINT_NAMES = tuple(CONFIG.assets.arm10_joints)


_ARM_IDX_TO_REDUCED: dict[int, int] = {}
_REDUCED_TO_ARM_IDX: dict[int, int] = {}


def _get_or_build_model() -> pin.Model:

    if _CACHE_PATH.exists():
        try:
            with open(_CACHE_PATH, "rb") as fh:
                return pickle.load(fh)
        except Exception:
            pass

    print("[IK] Building reduced model from URDF (first time, ~10s)...")
    robot = pin.RobotWrapper.BuildFromURDF(
        str(_URDF_PATH), str(_URDF_DIR), pin.JointModelFreeFlyer()
    )
    reduced = robot.buildReducedRobot(
        list_of_joints_to_lock=list(_LOCKED_JOINTS),
        reference_configuration=np.array([0.0] * robot.model.nq),
    )


    global _ARM_IDX_TO_REDUCED, _REDUCED_TO_ARM_IDX
    for arm_i, joint_name in enumerate(_ARM10_JOINT_NAMES):
        try:
            rj_id = reduced.model.getJointId(joint_name)
            rj = reduced.model.joints[rj_id]
            red_i = rj.idx_q
            _ARM_IDX_TO_REDUCED[arm_i] = red_i
            _REDUCED_TO_ARM_IDX[red_i] = arm_i
        except Exception:
            print(f"[IK] WARNING: joint '{joint_name}' not found in reduced model")

    with open(_CACHE_PATH, "wb") as fh:
        pickle.dump(reduced.model, fh)
    print("[IK] Model cached.")
    return reduced.model


class R1A5ArmIK:


    def __init__(self, side: str):

        if side not in ("left", "right"):
            raise ValueError("side must be 'left' or 'right'")
        self._side = side
        self._ee_frame_name = f"{'L' if side == 'left' else 'R'}_ee"


        self._model = _get_or_build_model()


        prefix = "left_" if side == "left" else "right_"
        self._arm_joint_names = [prefix + s for s in
            ("shoulder_pitch_joint", "shoulder_roll_joint",
             "shoulder_yaw_joint", "elbow_joint", "wrist_roll_joint")]
        self._arm_q_idx: list[int] = []
        self._arm_v_idx: list[int] = []
        for name in self._arm_joint_names:
            try:
                rj = self._model.joints[self._model.getJointId(name)]
                self._arm_q_idx.append(rj.idx_q)
                self._arm_v_idx.append(rj.idx_v)
            except Exception:
                raise ValueError(f"Joint '{name}' not found in reduced model")


        wrist_joint_name = f"{prefix}wrist_roll_joint"
        wrist_jid = self._model.getJointId(wrist_joint_name)

        if self._model.existFrame(self._ee_frame_name):
            self._ee_frame_id = self._model.getFrameId(self._ee_frame_name)
        else:
            self._ee_frame_id = self._model.addFrame(
                pin.Frame(
                    self._ee_frame_name,
                    wrist_jid,
                    pin.SE3(np.eye(3), np.array([0.20, 0.0, 0.0])),
                    pin.FrameType.OP_FRAME,
                )
            )


        self._data = self._model.createData()


        self.damping: float = 0.02
        self.max_delta_q: float = 0.15


        self.translation_weight: float = 1.0
        self.rotation_weight: float = 0.5

        if side == "left":
            self._joint_limits_low = np.array([
                -3.142, -0.227, -1.920, -0.976, -1.920])
            self._joint_limits_high = np.array([
                2.094, 2.478, 1.920, 2.185, 1.920])
        else:
            self._joint_limits_low = np.array([
                -3.142, -2.478, -1.920, -0.976, -1.920])
            self._joint_limits_high = np.array([
                2.094, 0.227, 1.920, 2.185, 1.920])

    def get_ee_pose(self, q_arm: np.ndarray) -> pin.SE3:

        q_full = np.zeros(self._model.nq)
        q_full[0:7] = [0, 0, 0, 1, 0, 0, 0]
        for i, qi in enumerate(self._arm_q_idx):
            q_full[qi] = q_arm[i]
        pin.framesForwardKinematics(self._model, self._data, q_full)
        return self._data.oMf[self._ee_frame_id].copy()

    def solve(self, q_current: np.ndarray, delta_ee: np.ndarray) -> np.ndarray:

        q = np.asarray(q_current, dtype=float)
        if q.shape != (5,):
            raise ValueError(f"Expected (5,) joint angles, got {q.shape}")

        q_full = np.zeros(self._model.nq)
        q_full[0:7] = [0, 0, 0, 1, 0, 0, 0]
        for i, qi in enumerate(self._arm_q_idx):
            q_full[qi] = q[i]


        pin.computeJointJacobians(self._model, self._data, q_full)
        pin.framesForwardKinematics(self._model, self._data, q_full)
        J_full = pin.getFrameJacobian(
            self._model, self._data, self._ee_frame_id,
            pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
        )


        J = np.zeros((6, 5))
        for j in range(5):
            J[:, j] = J_full[:, self._arm_v_idx[j]]


        W = np.diag([self.translation_weight] * 3 + [self.rotation_weight] * 3)
        J_w = W @ J
        err_w = W @ delta_ee


        JTJ = J_w.T @ J_w
        damped = JTJ + self.damping ** 2 * np.eye(5)
        try:
            dq = np.linalg.solve(damped, J_w.T @ err_w)
        except np.linalg.LinAlgError:
            dq = np.zeros(5)


        dq = np.clip(dq, -self.max_delta_q, self.max_delta_q)


        q_new = q + dq
        q_new = np.clip(q_new, self._joint_limits_low, self._joint_limits_high)
        return q_new


class R1A5DualArmIK:


    def __init__(self):
        self.left = R1A5ArmIK("left")
        self.right = R1A5ArmIK("right")


        self.left_active = False
        self.right_active = False
        self._left_anchor_ee: pin.SE3 | None = None
        self._right_anchor_ee: pin.SE3 | None = None
        self._left_anchor_pico_pos: list[float] | None = None
        self._left_anchor_pico_quat: list[float] | None = None
        self._right_anchor_pico_pos: list[float] | None = None
        self._right_anchor_pico_quat: list[float] | None = None


        self._R_pico_to_robot = np.array([
            [0,  0,  1],
            [-1, 0,  0],
            [0,  1,  0],
        ])


        self.pos_gain: float = 1.0
        self.rot_gain: float = 0.5
        self.deadzone_pos_m: float = 0.015
        self.deadzone_rot_rad: float = 0.05

    def _quat_to_rotvec_xyzw(self, q: list[float]) -> np.ndarray:

        qx, qy, qz, qw = [float(c) for c in q]
        norm = np.sqrt(qx*qx + qy*qy + qz*qz)
        if norm < 1e-10:
            return np.zeros(3)
        angle = 2.0 * np.arctan2(norm, qw)
        return np.array([qx, qy, qz]) / norm * angle

    def _quat_conjugate_xyzw(self, q: list[float]) -> list[float]:
        return [-q[0], -q[1], -q[2], q[3]]

    def _quat_multiply_xyzw(self, a: list[float], b: list[float]) -> list[float]:
        ax, ay, az, aw = a
        bx, by, bz, bw = b
        return [
            aw*bx + ax*bw + ay*bz - az*by,
            aw*by - ax*bw + ay*bw + az*bx,
            aw*bz + ax*bw - ay*bx + az*bw,
            aw*bw - ax*bx - ay*by - az*bz,
        ]

    def _compute_ee_delta(self, side: str, pico_pos, pico_quat) -> np.ndarray:

        anchor_pos = self._left_anchor_pico_pos if side == "left" else self._right_anchor_pico_pos
        anchor_quat = self._left_anchor_pico_quat if side == "left" else self._right_anchor_pico_quat
        if anchor_pos is None or anchor_quat is None:
            return np.zeros(6)


        dp_pico = np.array([
            float(pico_pos[0]) - float(anchor_pos[0]),
            float(pico_pos[1]) - float(anchor_pos[1]),
            float(pico_pos[2]) - float(anchor_pos[2]),
        ])


        aq_conj = self._quat_conjugate_xyzw(anchor_quat)
        dq = self._quat_multiply_xyzw(list(pico_quat[:4]), aq_conj)
        rotvec = self._quat_to_rotvec_xyzw(dq)


        dp_robot = self._R_pico_to_robot @ dp_pico
        dr_robot = self._R_pico_to_robot @ rotvec


        for i in range(3):
            if abs(dp_robot[i]) < self.deadzone_pos_m:
                dp_robot[i] = 0.0
            if abs(dr_robot[i]) < self.deadzone_rot_rad:
                dr_robot[i] = 0.0


        dp_robot = dp_robot * self.pos_gain
        dr_robot = dr_robot * self.rot_gain

        return np.concatenate([dp_robot, dr_robot])

    def update(self, current_q: list[float], pico_state: dict) -> dict:

        result = {"left": None, "right": None}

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

            self._ensure_active(side, pos, quat, current_q)
            delta_ee = self._compute_ee_delta(side, pos, quat)

            if side == "left":
                q5 = np.array(current_q[:5])
            else:
                q5 = np.array(current_q[5:10])

            q_new = self.left.solve(q5, delta_ee) if side == "left" else self.right.solve(q5, delta_ee)
            result[side] = q_new.tolist()

        return result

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

    def _ensure_active(self, side: str, pos, quat, current_q):
        if side == "left":
            if not self.left_active:
                self.left_active = True
                self._left_anchor_pico_pos = list(pos[:3])
                self._left_anchor_pico_quat = list(quat[:4])

                self._left_anchor_ee = self.left.get_ee_pose(np.array(current_q[:5]))
        else:
            if not self.right_active:
                self.right_active = True
                self._right_anchor_pico_pos = list(pos[:3])
                self._right_anchor_pico_quat = list(quat[:4])
                self._right_anchor_ee = self.right.get_ee_pose(np.array(current_q[5:10]))


if __name__ == "__main__":
    print("=== R1 A5 Jacobian IK Test ===")

    left_ik = R1A5ArmIK("left")
    right_ik = R1A5ArmIK("right")


    q_zero = np.zeros(5)


    ee_left = left_ik.get_ee_pose(q_zero)
    ee_right = right_ik.get_ee_pose(q_zero)
    print(f"Left  EE pos @q=0: {ee_left.translation}")
    print(f"Right EE pos @q=0: {ee_right.translation}")


    delta = np.array([0.05, 0.0, 0.0, 0.0, 0.0, 0.0])
    q_new = left_ik.solve(q_zero, delta)
    print(f"Left  q after {delta[0]*100:.0f}cm forward: {np.round(q_new, 3)}")


    ee_new = left_ik.get_ee_pose(q_new)
    print(f"Left  EE pos after move: {ee_new.translation}")

    print("\nDual-arm IK ready!")

