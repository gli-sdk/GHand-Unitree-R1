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

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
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
            self.init_data = sol_q
            return sol_q
        except Exception as e:
            print(f"[R1_A5_ArmIK] solve failed, holding current q: {e}")
            if current_lr_arm_motor_q is not None:
                fallback = np.asarray(current_lr_arm_motor_q, dtype=float).ravel()
            else:
                fallback = np.asarray(self.init_data, dtype=float).ravel()
            return fallback.copy()

    def get_ee_pose(self, q_10, side: str) -> np.ndarray:
        q = np.asarray(q_10, dtype=float).ravel()
        if side == "left":
            return np.array(self.fk_left(q), dtype=float).reshape(4, 4)
        return np.array(self.fk_right(q), dtype=float).reshape(4, 4)
