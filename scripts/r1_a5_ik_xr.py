#!/usr/bin/env python3


from __future__ import annotations

import os
import pickle
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import casadi

import pinocchio as pin

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config
CONFIG = load_config()


_URDF_PATH = CONFIG.paths.package.ik_urdf
_XR_CACHE = CONFIG.paths.package.ik_xr_cache
_ARM10_JOINT_NAMES = tuple(CONFIG.assets.arm10_joints)


_AXIS_MAP = {
    "0 1 0": np.array([0.0, 1.0, 0.0]),
    "1 0 0": np.array([1.0, 0.0, 0.0]),
    "0 0 1": np.array([0.0, 0.0, 1.0]),
}


class WeightedMovingFilter:
    def __init__(self, weights: np.ndarray, data_size: int = 10):
        self._window_size = len(weights)
        self._weights = np.asarray(weights, dtype=float)
        assert np.isclose(np.sum(self._weights), 1.0), \
            "[WMF] sum of weights must be 1.0!"
        self._data_size = data_size
        self._filtered_data = np.zeros(self._data_size)
        self._data_queue: list[np.ndarray] = []

    def _apply_filter(self) -> np.ndarray:
        if len(self._data_queue) < self._window_size:
            return self._data_queue[-1]
        data_array = np.array(self._data_queue)
        return np.sum(data_array * self._weights[::-1, None], axis=0)

    def add_data(self, new_data: np.ndarray):
        assert len(new_data) == self._data_size
        if len(self._data_queue) > 0 and np.array_equal(new_data, self._data_queue[-1]):
            return
        if len(self._data_queue) >= self._window_size:
            self._data_queue.pop(0)
        self._data_queue.append(new_data)
        self._filtered_data = self._apply_filter()

    @property
    def filtered_data(self):
        return self._filtered_data


def _sx_skew3(v):
    return casadi.vertcat(
        casadi.horzcat(0, -v[2], v[1]),
        casadi.horzcat(v[2], 0, -v[0]),
        casadi.horzcat(-v[1], v[0], 0),
    )


def _sx_rot_mat(axis, q):
    K = _sx_skew3(axis)
    return casadi.SX.eye(3) + casadi.sin(q) * K + (1 - casadi.cos(q)) * K @ K


def _sx_se3_from_rot_trans(R, t):
    row0 = casadi.horzcat(R[0, 0], R[0, 1], R[0, 2], t[0])
    row1 = casadi.horzcat(R[1, 0], R[1, 1], R[1, 2], t[1])
    row2 = casadi.horzcat(R[2, 0], R[2, 1], R[2, 2], t[2])
    row3 = casadi.horzcat(0, 0, 0, 1)
    return casadi.vertcat(row0, row1, row2, row3)


def _sx_log3(R):
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    cos_angle = (trace - 1) / 2

    cos_angle = casadi.fmin(casadi.fmax(cos_angle, -1), 1)
    angle = casadi.acos(cos_angle)

    rx = R[2, 1] - R[1, 2]
    ry = R[0, 2] - R[2, 0]
    rz = R[1, 0] - R[0, 1]
    axis_norm = casadi.sqrt(rx * rx + ry * ry + rz * rz)

    eps = 1e-10
    scale = casadi.if_else(
        axis_norm < eps,
        0.5,
        angle / axis_norm,
    )
    return casadi.vertcat(rx, ry, rz) * scale


def _load_arm_axes() -> dict:
    axes = {}
    tree = ET.parse(str(_URDF_PATH))
    for joint in tree.iter("joint"):
        name = joint.get("name")
        if name is None or name not in _ARM10_JOINT_NAMES:
            continue
        axes[name] = _AXIS_MAP[joint.find("axis").get("xyz")]
    return axes


def _fk_chain(q, model, chain, axes, ee_offset_x):
    T = casadi.SX.eye(4)
    for j in chain:
        p = model.jointPlacements[j]
        Tp = _sx_se3_from_rot_trans(casadi.SX(p.rotation), casadi.SX(p.translation))
        axis = axes[model.names[j]]
        Tj = _sx_se3_from_rot_trans(_sx_rot_mat(axis, q[j - 1]), casadi.SX.zeros(3))
        T = T @ Tp @ Tj
    off = _sx_se3_from_rot_trans(casadi.SX.eye(3), casadi.SX([ee_offset_x, 0.0, 0.0]))
    return T @ off


def _build_casadi_fk(robot, ee_offset_x: float) -> tuple:
    model = robot.model
    axes = _load_arm_axes()
    q = casadi.SX.sym("q", 10, 1)
    T_left = _fk_chain(q, model, (1, 2, 3, 4, 5), axes, ee_offset_x)
    T_right = _fk_chain(q, model, (6, 7, 8, 9, 10), axes, ee_offset_x)
    return (
        casadi.Function("fk_left", [q], [T_left]),
        casadi.Function("fk_right", [q], [T_right]),
    )


class R1_A5_ArmIK:
    def __init__(self):
        if _XR_CACHE.exists():
            try:
                self.robot, self.reduced_robot = self._load_cache()
            except Exception as e:
                print(f"[R1_A5_ArmIK] cache load failed ({e}), rebuilding")
                try:
                    os.unlink(_XR_CACHE)
                except OSError:
                    pass
                self._build_model()
        else:
            print("[R1_A5_ArmIK] building model from URDF (slow)...")
            self._build_model()

        self.cq = casadi.SX.sym("q", self.reduced_robot.model.nq, 1)
        self.cTf_l = casadi.SX.sym("tf_l", 4, 4)
        self.cTf_r = casadi.SX.sym("tf_r", 4, 4)

        self.fk_left, self.fk_right = _build_casadi_fk(
            self.reduced_robot, float(CONFIG.ik.ee_offset_x)
        )

        self.translational_error = casadi.Function(
            "translational_error",
            [self.cq, self.cTf_l, self.cTf_r],
            [
                casadi.vertcat(
                    self.fk_left(self.cq)[:3, 3] - self.cTf_l[:3, 3],
                    self.fk_right(self.cq)[:3, 3] - self.cTf_r[:3, 3],
                )
            ],
        )
        self.rotational_error = casadi.Function(
            "rotational_error",
            [self.cq, self.cTf_l, self.cTf_r],
            [
                casadi.vertcat(
                    _sx_log3(self.fk_left(self.cq)[:3, :3] @ self.cTf_l[:3, :3].T),
                    _sx_log3(self.fk_right(self.cq)[:3, :3] @ self.cTf_r[:3, :3].T),
                )
            ],
        )

        self.opti = casadi.Opti()
        self.var_q = self.opti.variable(self.reduced_robot.model.nq)
        self.var_q_last = self.opti.parameter(self.reduced_robot.model.nq)
        self.param_tf_l = self.opti.parameter(4, 4)
        self.param_tf_r = self.opti.parameter(4, 4)
        self.translational_cost = casadi.sumsqr(
            self.translational_error(self.var_q, self.param_tf_l, self.param_tf_r)
        )
        self.rotation_cost = casadi.sumsqr(
            self.rotational_error(self.var_q, self.param_tf_l, self.param_tf_r)
        )
        self.regularization_cost = casadi.sumsqr(self.var_q)
        self.smooth_cost = casadi.sumsqr(self.var_q - self.var_q_last)
        bend_min = float(CONFIG.ik.elbow_bend_min)
        self.elbow_bend_cost = casadi.sumsqr(
            casadi.fmax(0.0, bend_min - self.var_q[3])
        ) + casadi.sumsqr(
            casadi.fmax(0.0, bend_min - self.var_q[8])
        )

        lb = np.array(self.reduced_robot.model.lowerPositionLimit)
        for name in ("left_elbow_joint", "right_elbow_joint"):
            idx = self.reduced_robot.model.idx_qs[self.reduced_robot.model.getJointId(name)]
            lb[idx] = max(lb[idx], float(CONFIG.ik.elbow_lower_limit))
        self.opti.subject_to(
            self.opti.bounded(
                lb,
                self.var_q,
                self.reduced_robot.model.upperPositionLimit,
            )
        )
        self.opti.minimize(
            50 * self.translational_cost
            + 0.5 * self.rotation_cost
            + 0.02 * self.regularization_cost
            + 0.1 * self.smooth_cost
            + float(CONFIG.ik.elbow_bend_weight) * self.elbow_bend_cost
        )

        opts = {
            "expand": True,
            "detect_simple_bounds": True,
            "calc_lam_p": False,
            "print_time": False,
            "ipopt.sb": "yes",
            "ipopt.print_level": 0,
            "ipopt.max_iter": 30,
            "ipopt.tol": 1e-4,
            "ipopt.acceptable_tol": 5e-4,
            "ipopt.acceptable_iter": 5,
            "ipopt.warm_start_init_point": "yes",
            "ipopt.derivative_test": "none",
            "ipopt.jacobian_approximation": "exact",
        }
        self.opti.solver("ipopt", opts)

        self.init_data = np.zeros(self.reduced_robot.model.nq)
        self.smooth_filter = WeightedMovingFilter(np.array([0.4, 0.3, 0.2, 0.1]), 10)

    def _build_model(self):
        model = pin.buildModelFromUrdf(str(_URDF_PATH))
        locked = [
            model.getJointId("waist_yaw_joint"),
            model.getJointId("head_pitch_joint"),
            model.getJointId("head_yaw_joint"),
        ]
        reduced_model = pin.buildReducedModel(model, locked, np.zeros(model.nq))
        ee = float(CONFIG.ik.ee_offset_x)
        reduced_model.addFrame(
            pin.Frame(
                "L_ee",
                reduced_model.getJointId("left_wrist_roll_joint"),
                pin.SE3(np.eye(3), np.array([ee, 0.0, 0.0])),
                pin.FrameType.OP_FRAME,
            )
        )
        reduced_model.addFrame(
            pin.Frame(
                "R_ee",
                reduced_model.getJointId("right_wrist_roll_joint"),
                pin.SE3(np.eye(3), np.array([ee, 0.0, 0.0])),
                pin.FrameType.OP_FRAME,
            )
        )
        self.robot = pin.RobotWrapper(model)
        self.reduced_robot = pin.RobotWrapper(reduced_model)
        self._save_cache()

    def _save_cache(self):
        data = {
            "robot_model": self.robot.model,
            "reduced_model": self.reduced_robot.model,
        }
        with open(_XR_CACHE, "wb") as f:
            pickle.dump(data, f)

    def _load_cache(self):
        with open(_XR_CACHE, "rb") as f:
            data = pickle.load(f)
        robot = pin.RobotWrapper()
        robot.model = data["robot_model"]
        robot.data = robot.model.createData()
        reduced_robot = pin.RobotWrapper()
        reduced_robot.model = data["reduced_model"]
        reduced_robot.data = reduced_robot.model.createData()
        return robot, reduced_robot

    def solve_ik(
        self,
        left_wrist,
        right_wrist,
        current_lr_arm_motor_q=None,
        current_lr_arm_motor_dq=None,
    ):
        if current_lr_arm_motor_q is not None:
            self.init_data = np.asarray(current_lr_arm_motor_q, dtype=float).ravel()
        self.opti.set_initial(self.var_q, self.init_data)
        self.opti.set_value(self.param_tf_l, left_wrist)
        self.opti.set_value(self.param_tf_r, right_wrist)
        self.opti.set_value(self.var_q_last, self.init_data)
        try:
            self.opti.solve()
            sol_q = np.asarray(self.opti.value(self.var_q), dtype=float).ravel()
            self.smooth_filter.add_data(sol_q)
            sol_q = np.asarray(self.smooth_filter.filtered_data, dtype=float).ravel()
            if current_lr_arm_motor_dq is not None:
                v = current_lr_arm_motor_dq * 0.0
            else:
                v = (sol_q - self.init_data) * 0.0
            self.init_data = sol_q
            sol_tauff = pin.rnea(
                self.reduced_robot.model,
                self.reduced_robot.data,
                sol_q,
                v,
                np.zeros(self.reduced_robot.model.nv),
            )
            return sol_q, sol_tauff
        except Exception as e:
            print(f"[R1_A5_ArmIK] solve failed, holding current q: {e}")
            if current_lr_arm_motor_q is not None:
                fallback = np.asarray(current_lr_arm_motor_q, dtype=float).ravel()
            else:
                fallback = np.asarray(self.init_data, dtype=float).ravel()
            return fallback.copy(), np.zeros(self.reduced_robot.model.nv)

    def get_ee_pose(self, q_10, side: str) -> np.ndarray:
        q = np.asarray(q_10, dtype=float).ravel()
        if side == "left":
            return np.array(self.fk_left(q), dtype=float).reshape(4, 4)
        return np.array(self.fk_right(q), dtype=float).reshape(4, 4)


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

        self._human_arm_length: float = CONFIG.ik.human_arm_length
        self._robot_arm_length: float = CONFIG.ik.robot_arm_length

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
            sol_q, _ = self._ik.solve_ik(target_left, target_right, q_arr, None)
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
