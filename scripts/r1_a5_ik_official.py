#!/usr/bin/env python3


from __future__ import annotations

import pickle
import sys
import time
from pathlib import Path
from typing import Optional

import numpy as np
import casadi

import pinocchio as pin

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config
CONFIG = load_config()


_URDF_PATH = CONFIG.paths.package.ik_urdf
_MODEL_DIR = CONFIG.paths.package.ik_urdf_dir
_ORIG_CACHE = CONFIG.paths.package.ik_cache
_CASADI_CACHE = CONFIG.paths.package.ik_casadi_cache
_ARM10_JOINT_NAMES = tuple(CONFIG.assets.arm10_joints)


_AXIS_MAP = {
    "JointModelRY": np.array([0, 1, 0], dtype=float),
    "JointModelRX": np.array([1, 0, 0], dtype=float),
    "JointModelRZ": np.array([0, 0, 1], dtype=float),
}


_ARM_LOWER = np.array(CONFIG.ik.arm_lower, dtype=float)
_ARM_UPPER = np.array(CONFIG.ik.arm_upper, dtype=float)


_ELBOW_REF = {
    "left":  np.array(CONFIG.ik.elbow_ref_left, dtype=float),
    "right": np.array(CONFIG.ik.elbow_ref_right, dtype=float),
}
_ELBOW_GUIDE_WEIGHT = CONFIG.ik.elbow_guide_weight


_SOFT_LOWER = np.array(CONFIG.ik.soft_lower, dtype=float)
_SOFT_UPPER = np.array(CONFIG.ik.soft_upper, dtype=float)
_SOFT_LIMIT_WEIGHT = CONFIG.ik.soft_limit_weight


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


def _build_casadi_fk() -> tuple:


    if not _ORIG_CACHE.exists():
        raise RuntimeError(f"Pinocchio model cache not found at {_ORIG_CACHE}. "
                           "Run r1_a5_ik.py first to build it.")

    with open(_ORIG_CACHE, "rb") as f:
        model = pickle.load(f)


    left_chain = [2, 3, 4, 5, 6]
    right_chain = [7, 8, 9, 10, 11]

    def _get_placement(joint_idx) -> np.ndarray:
        return model.jointPlacements[joint_idx].homogeneous.copy()

    def _get_axis(joint_idx) -> np.ndarray:
        jtype = model.joints[joint_idx].shortname()
        return _AXIS_MAP[jtype].copy()


    def _arm_fk_sx(q_sx, chain):

        T = casadi.SX.eye(4)
        for arm_i, joint_idx in enumerate(chain):
            M = _get_placement(joint_idx)
            axis = _get_axis(joint_idx)
            M_sx = casadi.DM(M)
            R_q = _sx_rot_mat(casadi.DM(axis), q_sx[arm_i])
            T_rot = _sx_se3_from_rot_trans(R_q, casadi.DM.zeros(3, 1))
            T = T @ M_sx @ T_rot


        M_ee = casadi.DM(np.eye(4))
        M_ee[0, 3] = CONFIG.ik.ee_offset_x
        T = T @ M_ee
        return T


    q_sx = casadi.SX.sym("q", 10)

    T_left = _arm_fk_sx(q_sx[:5], left_chain)
    T_right = _arm_fk_sx(q_sx[5:10], right_chain)

    fk_left = casadi.Function("fk_left", [q_sx], [T_left])
    fk_right = casadi.Function("fk_right", [q_sx], [T_right])

    return fk_left, fk_right


def _build_elbow_fk() -> tuple:

    if not _ORIG_CACHE.exists():
        raise RuntimeError(f"Pinocchio model cache not found at {_ORIG_CACHE}. "
                           "Run r1_a5_ik.py first to build it.")

    with open(_ORIG_CACHE, "rb") as f:
        model = pickle.load(f)


    left_chain = [2, 3, 4, 5]
    right_chain = [7, 8, 9, 10]

    def _elbow_pos_sx(q3, chain):
        T = casadi.SX.eye(4)
        for k, joint_idx in enumerate(chain[:-1]):
            M = casadi.DM(model.jointPlacements[joint_idx].homogeneous.copy())
            axis = casadi.DM(_AXIS_MAP[model.joints[joint_idx].shortname()].copy())
            R_q = _sx_rot_mat(axis, q3[k])
            T = T @ M @ _sx_se3_from_rot_trans(R_q, casadi.DM.zeros(3, 1))
        M_elb = casadi.DM(model.jointPlacements[chain[-1]].homogeneous.copy())
        T = T @ M_elb
        return T[:3, 3]

    q3 = casadi.SX.sym("q3", 3)
    f_elbow_left = casadi.Function(
        "elbow_left", [q3], [_elbow_pos_sx(q3, left_chain)])
    f_elbow_right = casadi.Function(
        "elbow_right", [q3], [_elbow_pos_sx(q3, right_chain)])
    return f_elbow_left, f_elbow_right


def _extract_arm_geometry(fk_left, fk_right, fk_elbow_left, fk_elbow_right):

    with open(_ORIG_CACHE, "rb") as f:
        model = pickle.load(f)
    S_left = np.array(model.jointPlacements[2].homogeneous[:3, 3], dtype=float)
    S_right = np.array(model.jointPlacements[7].homogeneous[:3, 3], dtype=float)

    elb_l = np.array(fk_elbow_left(np.zeros(3))).ravel()
    elb_r = np.array(fk_elbow_right(np.zeros(3))).ravel()
    ee_l = np.array(fk_left(np.zeros(10))).reshape(4, 4)[:3, 3]
    ee_r = np.array(fk_right(np.zeros(10))).reshape(4, 4)[:3, 3]

    lu = 0.5 * (np.linalg.norm(elb_l - S_left) + np.linalg.norm(elb_r - S_right))
    lh = 0.5 * (np.linalg.norm(ee_l - elb_l) + np.linalg.norm(ee_r - elb_r))
    return {"left": S_left, "right": S_right}, float(lu), float(lh)


class R1A5ArmIKOfficial:


    def __init__(self):
        np.set_printoptions(precision=5, suppress=True, linewidth=200)


        _cache_L = Path(str(_CASADI_CACHE) + "_L.casadi")
        _cache_R = Path(str(_CASADI_CACHE) + "_R.casadi")
        if _cache_L.exists() and _cache_R.exists():
            print("[CasADi-IK] Loading cached CasADi functions...")
            self.fk_left = casadi.Function.load(str(_cache_L))
            self.fk_right = casadi.Function.load(str(_cache_R))
        else:
            print("[CasADi-IK] Building CasADi FK from Pinocchio model (~5s)...")
            self.fk_left, self.fk_right = _build_casadi_fk()
            self.fk_left.save(str(_CASADI_CACHE) + "_L.casadi")
            self.fk_right.save(str(_CASADI_CACHE) + "_R.casadi")
            print("[CasADi-IK] CasADi FK cached.")


        self.fk_elbow_left, self.fk_elbow_right = _build_elbow_fk()


        self._shoulder_pos, self._lu, self._lh = _extract_arm_geometry(
            self.fk_left, self.fk_right, self.fk_elbow_left, self.fk_elbow_right)


        self._build_optimization()


        self._build_optimization_single()


        self.init_data = np.zeros(10)


        self.smooth_filter = WeightedMovingFilter(
            np.array([0.4, 0.3, 0.2, 0.1]), data_size=10)

    def _build_optimization(self):


        self.opti = casadi.Opti()
        self.var_q = self.opti.variable(10)


        self.param_TL = self.opti.parameter(4, 4)
        self.param_TR = self.opti.parameter(4, 4)
        self.param_q_last = self.opti.parameter(10)


        TL_current = self.fk_left(self.var_q)
        TR_current = self.fk_right(self.var_q)


        pos_err_L = TL_current[:3, 3] - self.param_TL[:3, 3]
        pos_err_R = TR_current[:3, 3] - self.param_TR[:3, 3]
        t_cost = casadi.sumsqr(pos_err_L) + casadi.sumsqr(pos_err_R)


        R_L_current = TL_current[:3, :3]
        R_R_current = TR_current[:3, :3]
        R_L_target = self.param_TL[:3, :3]
        R_R_target = self.param_TR[:3, :3]
        rot_err_L = _sx_log3(R_L_current @ R_L_target.T)
        rot_err_R = _sx_log3(R_R_current @ R_R_target.T)
        r_cost = casadi.sumsqr(rot_err_L) + casadi.sumsqr(rot_err_R)


        reg_cost = casadi.sumsqr(self.var_q)
        smooth_cost = casadi.sumsqr(self.var_q - self.param_q_last)


        lower = np.array([
            -3.142, -0.227, -1.920, -0.976, -1.920,
            -3.142, -2.478, -1.920, -0.976, -1.920,
        ])
        upper = np.array([
            2.094, 2.478, 1.920, 2.185, 1.920,
            2.094, 0.227, 1.920, 2.185, 1.920,
        ])
        self.opti.subject_to(self.opti.bounded(lower, self.var_q, upper))


        self.opti.minimize(50 * t_cost + 0.5 * r_cost + 0.02 * reg_cost + 0.1 * smooth_cost)


        opts = {
            'expand': True,
            'detect_simple_bounds': True,
            'calc_lam_p': False,
            'print_time': False,
            'ipopt.sb': 'yes',
            'ipopt.print_level': 0,
            'ipopt.max_iter': 30,
            'ipopt.tol': 1e-4,
            'ipopt.acceptable_tol': 5e-4,
            'ipopt.acceptable_iter': 5,
            'ipopt.warm_start_init_point': 'yes',
            'ipopt.derivative_test': 'none',
            'ipopt.jacobian_approximation': 'exact',
        }
        self.opti.solver("ipopt", opts)

    def solve_ik(
        self,
        left_wrist: np.ndarray,
        right_wrist: np.ndarray,
        current_q_10: np.ndarray | None = None,
    ) -> np.ndarray:

        if current_q_10 is not None:
            self.init_data = np.asarray(current_q_10, dtype=float)

        self.opti.set_initial(self.var_q, self.init_data)
        self.opti.set_value(self.param_TL, left_wrist)
        self.opti.set_value(self.param_TR, right_wrist)
        self.opti.set_value(self.param_q_last, self.init_data)

        try:
            sol = self.opti.solve()
            sol_q = np.array(self.opti.value(self.var_q)).ravel()
        except Exception as e:
            print(f"[CasADi-IK] Solver did not converge: {e}")
            try:
                sol_q = np.array(self.opti.debug.value(self.var_q)).ravel()
            except Exception:
                if current_q_10 is not None:
                    return np.asarray(current_q_10)
                return self.init_data.copy()


        self.smooth_filter.add_data(sol_q)
        sol_q = self.smooth_filter.filtered_data
        self.init_data = sol_q
        return sol_q

    def _build_optimization_single(self):

        q5_sym = casadi.SX.sym("q5", 5)
        self.fk_left_5 = casadi.Function(
            "fk_left_5", [q5_sym],
            [self.fk_left(casadi.vertcat(q5_sym, casadi.SX.zeros(5)))])
        self.fk_right_5 = casadi.Function(
            "fk_right_5", [q5_sym],
            [self.fk_right(casadi.vertcat(casadi.SX.zeros(5), q5_sym))])

        opts = {
            'expand': True,
            'detect_simple_bounds': True,
            'calc_lam_p': False,
            'print_time': False,
            'ipopt.sb': 'yes',
            'ipopt.print_level': 0,
            'ipopt.max_iter': 30,
            'ipopt.tol': 1e-4,
            'ipopt.acceptable_tol': 5e-4,
            'ipopt.acceptable_iter': 5,
            'ipopt.warm_start_init_point': 'yes',
            'ipopt.derivative_test': 'none',
            'ipopt.jacobian_approximation': 'exact',
        }

        self._arm_opti = {}
        self._arm_var_q = {}
        self._arm_param_T = {}
        self._arm_param_last = {}
        self._arm_param_elbow = {}
        self._arm_filter = {}
        self._arm_init = {}

        for side, fk_fn, fk_elbow, lo, hi, slo, shi in (
            ("left", self.fk_left_5, self.fk_elbow_left,
             _ARM_LOWER[:5], _ARM_UPPER[:5], _SOFT_LOWER[:5], _SOFT_UPPER[:5]),
            ("right", self.fk_right_5, self.fk_elbow_right,
             _ARM_LOWER[5:], _ARM_UPPER[5:], _SOFT_LOWER[5:], _SOFT_UPPER[5:]),
        ):
            opti = casadi.Opti()
            vq = opti.variable(5)
            pT = opti.parameter(4, 4)
            plast = opti.parameter(5)

            T_cur = fk_fn(vq)
            pos_err = T_cur[:3, 3] - pT[:3, 3]
            R_cur = T_cur[:3, :3]
            R_tgt = pT[:3, :3]
            rot_err = _sx_log3(R_cur @ R_tgt.T)
            t_cost = casadi.sumsqr(pos_err)
            r_cost = casadi.sumsqr(rot_err)
            reg_cost = casadi.sumsqr(vq)
            smooth_cost = casadi.sumsqr(vq - plast)


            elbow = fk_elbow(vq[:3])
            p_elbow_ref = opti.parameter(3)
            elbow_cost = _ELBOW_GUIDE_WEIGHT * casadi.sumsqr(elbow - p_elbow_ref)


            soft_cost = _SOFT_LIMIT_WEIGHT * (
                casadi.sumsqr(casadi.fmax(casadi.DM(slo) - vq, 0))
                + casadi.sumsqr(casadi.fmax(vq - casadi.DM(shi), 0)))

            opti.subject_to(opti.bounded(lo, vq, hi))
            opti.minimize(50 * t_cost + 0.5 * r_cost + 0.02 * reg_cost
                          + 0.1 * smooth_cost + elbow_cost + soft_cost)
            opti.solver("ipopt", opts)

            self._arm_opti[side] = opti
            self._arm_var_q[side] = vq
            self._arm_param_T[side] = pT
            self._arm_param_last[side] = plast
            self._arm_param_elbow[side] = p_elbow_ref
            self._arm_filter[side] = WeightedMovingFilter(
                np.array([0.4, 0.3, 0.2, 0.1]), data_size=5)
            self._arm_init[side] = None

    def solve_ik_single(self, side: str, target_se3, current_q5) -> np.ndarray:

        cur5 = np.asarray(current_q5, dtype=float).ravel()
        warm = self._arm_init.get(side)
        warm = warm if warm is not None else cur5

        opti = self._arm_opti[side]
        vq = self._arm_var_q[side]
        opti.set_value(self._arm_param_T[side], target_se3)
        opti.set_value(self._arm_param_last[side], warm)
        opti.set_value(self._arm_param_elbow[side],
                       self._compute_elbow_ref(side, target_se3[:3, 3]))
        opti.set_initial(vq, warm)

        try:
            sol = opti.solve()
            sol_q5 = np.array(opti.value(vq)).ravel()
        except Exception:
            sol_q5 = warm.copy()

        filt = self._arm_filter[side]
        filt.add_data(sol_q5)
        out = np.array(filt.filtered_data)


        out[2] = float(np.clip(out[2], -0.75, 0.75))
        self._arm_init[side] = out
        return out

    def get_ee_pose(self, q_10: np.ndarray, side: str) -> np.ndarray:

        q = np.asarray(q_10, dtype=float).reshape(1, 10)
        if side == "left":
            return np.array(self.fk_left(q)).reshape(4, 4)
        else:
            return np.array(self.fk_right(q)).reshape(4, 4)

    def _compute_elbow_ref(self, side: str, ee_pos) -> np.ndarray:

        S = self._shoulder_pos[side]
        P = np.asarray(ee_pos, dtype=float).ravel()
        v = P - S
        D = np.linalg.norm(v)
        if D < 1e-3 or D > self._lu + self._lh or D < abs(self._lu - self._lh) + 1e-3:
            return np.array(_ELBOW_REF[side], dtype=float)
        n = v / D
        d = float(np.clip((self._lu ** 2 - self._lh ** 2 + D ** 2) / (2.0 * D),
                          0.0, self._lu))
        r = float(np.sqrt(max(0.0, self._lu ** 2 - d ** 2)))
        C = S + d * n

        z = np.array([0.0, 0.0, 1.0])
        u = -z - n * float(np.dot(-z, n))
        un = float(np.linalg.norm(u))
        if un < 1e-4:

            return np.array(_ELBOW_REF[side], dtype=float)
        u = u / un
        return C + r * u


class PicoR1DualArmIK:


    def __init__(self):
        self._ik = R1A5ArmIKOfficial()


        self.left_active = False
        self.right_active = False
        self._left_anchor_ee: np.ndarray | None = None
        self._right_anchor_ee: np.ndarray | None = None
        self._left_anchor_pico_pos: list[float] | None = None
        self._left_anchor_pico_quat: list[float] | None = None
        self._right_anchor_pico_pos: list[float] | None = None
        self._right_anchor_pico_quat: list[float] | None = None


        self._R_pico_to_robot = np.array([
            [0,  0, -1],
            [-1, 0,  0],
            [0,  1,  0],
        ])


        self.pos_gain: float = CONFIG.ik.pos_gain
        self.rot_gain: float = CONFIG.ik.rot_gain
        self.deadzone_pos_m: float = CONFIG.ik.deadzone_pos_m
        self.deadzone_rot_rad: float = CONFIG.ik.deadzone_rot_rad


        self._rot_pitch_yaw_keep: float = 0.0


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


    def update(
        self,
        current_q_10: list[float],
        pico_state: dict,
    ) -> dict:

        result = {"left": None, "right": None}


        target_left: np.ndarray | None = None
        target_right: np.ndarray | None = None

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
        if target_left is not None:
            result["left"] = self._ik.solve_ik_single(
                "left", target_left, q_arr[:5]).tolist()
        if target_right is not None:
            result["right"] = self._ik.solve_ik_single(
                "right", target_right, q_arr[5:10]).tolist()
        return result

    def _compute_target_se3(
        self, side: str, pico_pos, pico_quat
    ) -> np.ndarray:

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
        dp_robot = dp_robot * scale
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

    def _ensure_active(self, side: str, pos, quat, current_q_10: list[float]):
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


if __name__ == "__main__":
    print("=== R1 A5 Official CasADi IK Test ===\n")

    ik = R1A5ArmIKOfficial()
    q_zero = np.zeros(10)


    left_ee = ik.get_ee_pose(q_zero, "left")
    right_ee = ik.get_ee_pose(q_zero, "right")
    print(f"Left  EE @q=0: pos={np.round(left_ee[:3, 3], 4)}")
    print(f"Right EE @q=0: pos={np.round(right_ee[:3, 3], 4)}\n")


    target_l = left_ee.copy()
    target_r = right_ee.copy()
    target_l[0, 3] += CONFIG.ik.reach_offset_x
    target_r[0, 3] += CONFIG.ik.reach_offset_x

    print("Solving IK for 5cm forward displacement...")
    t0 = time.time()
    q_new = ik.solve_ik(target_l, target_r, q_zero)
    dt = time.time() - t0
    print(f"Solved in {dt*1000:.0f}ms")
    print(f"q_new: {np.round(q_new, 3)}")


    new_left = ik.get_ee_pose(q_new, "left")
    err = np.linalg.norm(new_left[:3, 3] - target_l[:3, 3]) * 1000
    print(f"Position error: {err:.1f}mm")


    target_l[0, 3] += CONFIG.ik.touch_offset_x
    t0 = time.time()
    q_new2 = ik.solve_ik(target_l, target_r, q_new)
    dt = time.time() - t0
    print(f"Second solve: {dt*1000:.0f}ms")
    print(f"q_new2: {np.round(q_new2, 3)}\n")

    print("=== Pico Dual Arm IK Wrapper Test ===")
    pico_ik = PicoR1DualArmIK()
    print("PicoR1DualArmIK created OK")
    print("\nOfficial CasADi IK ready!")

