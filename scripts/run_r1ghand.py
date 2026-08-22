#!/usr/bin/env python3


from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from isaaclab.app import AppLauncher

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config
CONFIG = load_config()

parser = argparse.ArgumentParser()
parser.add_argument("--mode", choices=["auto", "gui"], default="gui")
parser.add_argument("--config", type=str,
                    default=str(CONFIG.paths.package.poses_yaml))
parser.add_argument("--usd", type=str,
                    default=str(CONFIG.paths.package.usd))
parser.add_argument("--control-file", type=str,
                    default=str(CONFIG.paths.runtime.control_file))
parser.add_argument("--state-file", type=str,
                    default=str(CONFIG.paths.runtime.state_file))
parser.add_argument("--obj-control-file", type=str,
                    default=str(CONFIG.paths.runtime.object_control_file))
parser.add_argument("--obj-state-file", type=str,
                    default=str(CONFIG.paths.runtime.object_state_file))
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import numpy as np
import torch
import warp as wp
import yaml
import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import Articulation, ArticulationCfg, RigidObject, RigidObjectCfg
from isaaclab.sim import SimulationContext
from pxr import PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade


ARM_STIFFNESS = CONFIG.physics.gains.arm_stiffness
ARM_DAMPING = CONFIG.physics.gains.arm_damping
HAND_STIFFNESS = CONFIG.physics.gains.hand_stiffness
HAND_DAMPING = CONFIG.physics.gains.hand_damping
HAND_ARMATURE = CONFIG.physics.gains.hand_armature

FRICTION_STATIC = CONFIG.physics.friction.static
FRICTION_DYNAMIC = CONFIG.physics.friction.dynamic
RESTITUTION = CONFIG.physics.friction.restitution

SMOOTH_ALPHA_SLIDER = CONFIG.physics.smoothing.alpha_slider
SMOOTH_ALPHA_ARM = CONFIG.physics.smoothing.alpha_arm
SMOOTH_ALPHA_PRESET = CONFIG.physics.smoothing.alpha_preset

MAX_DEPEN_VEL = CONFIG.physics.solver.max_depenetration_velocity
SOLVER_POS_ITER = CONFIG.physics.solver.position_iterations
SOLVER_VEL_ITER = CONFIG.physics.solver.velocity_iterations


URDF_PATH = CONFIG.paths.package.urdf
CONFIG_PATH = Path(args_cli.config)


def _load_poses_yaml(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def load_joint_limits(urdf_path: Path) -> dict[str, tuple[float, float]]:
    root = ET.parse(urdf_path).getroot()
    limits: dict[str, tuple[float, float]] = {}
    for joint in root.findall("joint"):
        name = joint.get("name")
        limit = joint.find("limit")
        if limit is None or name is None:
            continue
        limits[name] = (
            float(limit.get("lower", "-3.14159265")),
            float(limit.get("upper", "3.14159265")),
        )
    return limits


def parse_adjacent_link_pairs(urdf_path: Path) -> list[tuple[str, str]]:
    root = ET.parse(urdf_path).getroot()
    pairs: list[tuple[str, str]] = []
    for joint in root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        pairs.append((parent.get("link"), child.get("link")))
    return pairs


def find_prims_by_name(stage, root_path: str, names: set[str]) -> dict[str, Usd.Prim]:
    root = stage.GetPrimAtPath(root_path)
    result: dict[str, Usd.Prim] = {}
    if not root or not root.IsValid():
        return result
    for prim in Usd.PrimRange(root):
        n = prim.GetName()
        if n in names and n not in result:
            result[n] = prim
    return result


def setup_friction_materials(stage, robot_prim_path):
    mat = UsdShade.Material.Define(stage, "/World/HighFrictionMat")
    mapi = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    mapi.CreateStaticFrictionAttr().Set(FRICTION_STATIC)
    mapi.CreateDynamicFrictionAttr().Set(FRICTION_DYNAMIC)
    mapi.CreateRestitutionAttr().Set(RESTITUTION)
    robot = stage.GetPrimAtPath(robot_prim_path)
    if robot and robot.IsValid():
        count = 0
        for prim in Usd.PrimRange(robot):
            n = prim.GetName()
            if n.endswith("_link"):
                try:
                    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                        mat, UsdShade.Tokens.strongerThanDescendants, "physics")
                    count += 1
                except Exception:
                    pass
        print(f"[INFO] High-friction material bound to {count} robot links")


def setup_adjacent_link_filtering(stage, robot_prim_path, pairs):
    root = stage.GetPrimAtPath(robot_prim_path)
    if not root or not root.IsValid():
        return
    name_to_prim = find_prims_by_name(stage, robot_prim_path,
                                      {n for p in pairs for n in p})
    api = UsdPhysics.FilteredPairsAPI.Apply(root)
    targets, count = [], 0
    for a_name, b_name in pairs:
        pa, pb = name_to_prim.get(a_name), name_to_prim.get(b_name)
        if pa and pa.IsValid() and pb and pb.IsValid():
            targets += [pa.GetPath(), pb.GetPath()]
            count += 1
    if targets:
        api.CreateFilteredPairsRel().SetTargets(targets)
        print(f"[INFO] Filtered {count} adjacent link collision pairs")


def _apply_contact_offsets(prim, contact_offset, rest_offset):
    if not prim.HasAPI(UsdPhysics.CollisionAPI):
        UsdPhysics.CollisionAPI.Apply(prim)
    pc = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    pc.CreateContactOffsetAttr().Set(contact_offset)
    pc.CreateRestOffsetAttr().Set(rest_offset)


def setup_collision_properties(stage, path):
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        return
    count = 0
    for p in Usd.PrimRange(prim):
        if p.IsA(UsdGeom.Gprim) and p.HasAPI(UsdPhysics.CollisionAPI):
            name = p.GetName()
            if any(x in name for x in ("thumb", "index", "middle", "ring", "little")):
                _apply_contact_offsets(p, 0.02, 0.003)
            else:
                _apply_contact_offsets(p, 0.01, 0.001)
            count += 1
    print(f"[INFO] Collision offsets set on {count} geometry prim(s)")


def name_to_index(joint_names, name):
    for i, jn in enumerate(joint_names):
        if jn == name:
            return i
    pat = re.compile(r"(?:^|_)" + re.escape(name) + r"(?:$|_)")
    for i, jn in enumerate(joint_names):
        if pat.search(jn):
            return i
    return None


def build_dof_name_map(joint_names, names):
    m = {}
    for name in names:
        idx = name_to_index(joint_names, name)
        if idx is not None:
            m[name] = idx
    return m


def make_pose_tensor(joint_names, pose, device):
    arr = np.zeros(len(joint_names), dtype=np.float32)
    for name, val in pose.items():
        idx = name_to_index(joint_names, name)
        if idx is not None:
            arr[idx] = float(val)
    return torch.from_numpy(arr).unsqueeze(0).to(device)


def apply_dip_coupling(tensor, joint_names, ratio=CONFIG.physics.hand.dip_coupling_ratio):
    out = tensor.clone()
    for dip, pip in [("index_dip", "index_pip"), ("middle_dip", "middle_pip"),
                     ("ring_dip", "ring_pip"), ("little_dip", "little_pip"),
                     ("thumb_ip", "thumb_mcp")]:
        for side in ("left_", "right_"):
            di = name_to_index(joint_names, side + dip)
            pi = name_to_index(joint_names, side + pip)
            if di is not None and pi is not None:
                out[0, di] = max(0.0, min(1.5708, ratio * float(out[0, pi])))
    return out


def clamp_tensor(tensor, joint_names, limits):
    out = tensor.clone()
    for i, name in enumerate(joint_names):
        if name in limits:
            lo, hi = limits[name]
            out[0, i] = float(np.clip(out[0, i].item(), lo, hi))
    return out


def read_ctrl(path):
    try:
        if os.path.isfile(path):
            with open(path, "r") as f:
                return json.load(f)
    except Exception:
        pass
    return {}


def write_ctrl(path, data):
    tmp = path + ".tmp"
    try:
        with open(tmp, "w") as f:
            json.dump(data, f, indent=2)
        os.replace(tmp, path)
    except Exception as e:
        print(f"[WARN] write_ctrl: {e}")


def write_state(joint_names, positions, path):
    try:
        arr = positions[0].cpu().numpy()
        d = {
            "joint_names": list(joint_names),
            "joint_positions_by_index": {str(i): float(v) for i, v in enumerate(arr)},
        }
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(d, f)
        os.replace(tmp, path)
    except Exception as e:
        print(f"[WARN] write_state: {e}")


def main():

    if CONFIG_PATH.exists():
        cfg = _load_poses_yaml(str(CONFIG_PATH))
    else:
        cfg = {
            "arm_poses": {
                "home": {
                    "waist_roll_joint": 0.0, "waist_yaw_joint": 0.0,
                    "left_shoulder_pitch_joint": 0.0, "left_shoulder_roll_joint": 0.3,
                    "left_shoulder_yaw_joint": 0.0, "left_elbow_joint": 0.5,
                    "left_wrist_roll_joint": 0.0,
                    "right_shoulder_pitch_joint": 0.0, "right_shoulder_roll_joint": -0.3,
                    "right_shoulder_yaw_joint": 0.0, "right_elbow_joint": 0.5,
                    "right_wrist_roll_joint": 0.0,
                },
            },
            "hand_poses": {"open": {}, "grasp": {}},
            "dip_coupling_ratio": CONFIG.physics.hand.dip_coupling_ratio,
            "timings": {"home": 60, "reach": 150, "reset": 120},
        }
        CONFIG_PATH.parent.mkdir(parents=True, exist_ok=True)
        with open(CONFIG_PATH, "w") as f:
            yaml.dump(cfg, f)

    limits = load_joint_limits(URDF_PATH) if URDF_PATH.exists() else {}
    adjacent_pairs = parse_adjacent_link_pairs(URDF_PATH) if URDF_PATH.exists() else []


    adjacent_pairs += list(CONFIG.physics.extra_adjacent_pairs)

    home_arm = cfg.get("arm_poses", {}).get("home",
                cfg.get("arm_poses", {}).get("neutral", {}))
    home_hand = cfg.get("hand_poses", {}).get("open", {})
    initial_pose = {**home_arm, **home_hand}

    sim_cfg = sim_utils.SimulationCfg(
        dt=1.0 / 240.0, render_interval=1, gravity=(0.0, 0.0, -9.81))
    sim = SimulationContext(sim_cfg)
    sim.set_camera_view(eye=[1.5, -0.5, 1.0], target=[0.2, 0.0, 0.8])
    stage = sim.stage


    sim_utils.GroundPlaneCfg().func("/World/GroundPlane",
                                     sim_utils.GroundPlaneCfg())
    sim_utils.DomeLightCfg(intensity=2000.0).func(
        "/World/Light", sim_utils.DomeLightCfg(intensity=2000.0))

    scene_cfg = cfg.get("scene", {})
    robot_root_pos = tuple(scene_cfg.get("robot_root_pos", [0.0, 0.0, 0.74]))

    robot_root_rot = tuple(scene_cfg.get("robot_root_rot", [0.7071, 0.0, 0.0, 0.7071]))


    if "table_pos" in scene_cfg:
        table_pos = tuple(scene_cfg["table_pos"])
        table_surface_z = table_pos[2]
    else:
        table_surface_z = robot_root_pos[2] - CONFIG.physics.table.surface_drop
        table_pos = (robot_root_pos[0] + CONFIG.physics.table.offset_x,
                     robot_root_pos[1], table_surface_z)
    table_top_size = CONFIG.physics.table.top_size
    leg_radius = CONFIG.physics.table.leg_radius
    leg_height = table_surface_z - table_top_size[2] / 2.0

    table_top = RigidObject(RigidObjectCfg(
        prim_path="/World/TableTop",
        spawn=sim_utils.CuboidCfg(
            size=table_top_size,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=True, kinematic_enabled=True),
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True, contact_offset=0.005, rest_offset=0.0),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.6, 0.45, 0.3)),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(
            pos=(table_pos[0], table_pos[1], table_surface_z - table_top_size[2] / 2.0)),
    ))
    table_parts = [table_top]


    tx, ty = table_pos[0], table_pos[1]
    hsx, hsy = table_top_size[0] / 2.0 - 0.08, table_top_size[1] / 2.0 - 0.08
    for i, (lx, ly) in enumerate([(tx + hsx, ty + hsy), (tx + hsx, ty - hsy),
                                   (tx - hsx, ty + hsy), (tx - hsx, ty - hsy)]):
        leg = RigidObject(RigidObjectCfg(
            prim_path=f"/World/Leg_{i}",
            spawn=sim_utils.CylinderCfg(
                radius=leg_radius, height=leg_height,
                rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=True, kinematic_enabled=True),
                collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True, contact_offset=0.005, rest_offset=0.0),
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.5, 0.4, 0.3)),
            ),
            init_state=RigidObjectCfg.InitialStateCfg(pos=(lx, ly, leg_height / 2.0)),
        ))
        table_parts.append(leg)
    print(f"[INFO] Table: {table_top_size[0]}x{table_top_size[1]}m at Z={table_surface_z:.3f}, 4 legs")


    _axis_len = 0.5
    _axis_r = 0.01
    _root = np.array(robot_root_pos[:3])

    _qw, _qx, _qy, _qz = robot_root_rot
    _R_root = np.array([
        [1-2*(_qy**2+_qz**2), 2*(_qx*_qy-_qz*_qw), 2*(_qx*_qz+_qy*_qw)],
        [2*(_qx*_qy+_qz*_qw), 1-2*(_qx**2+_qz**2), 2*(_qy*_qz-_qx*_qw)],
        [2*(_qx*_qz-_qy*_qw), 2*(_qy*_qz+_qx*_qw), 1-2*(_qx**2+_qy**2)],
    ])
    for _axis_dir_local, _axis_color, _axis_label in [
        (np.array([1.0, 0.0, 0.0]), (1.0, 0.2, 0.2), "X"),
        (np.array([0.0, 1.0, 0.0]), (0.2, 1.0, 0.2), "Y"),
        (np.array([0.0, 0.0, 1.0]), (0.2, 0.4, 1.0), "Z"),
    ]:
        _dir_world = _R_root @ _axis_dir_local
        _mid = _root + _dir_world * (_axis_len / 2)

        _z = np.array([0.0, 0.0, 1.0])
        _d = _dir_world / np.linalg.norm(_dir_world)
        _v = np.cross(_z, _d)
        _c = np.dot(_z, _d)
        if _c < -0.9999:

            _rot_world = (0.0, 1.0, 0.0, 0.0)
        elif _c > 0.9999:
            _rot_world = (1.0, 0.0, 0.0, 0.0)
        else:
            _s = np.sqrt((1+_c)*2)
            _rot_world = (0.5*_s, _v[0]/_s, _v[1]/_s, _v[2]/_s)
        _ = RigidObject(RigidObjectCfg(
            prim_path=f"/World/Axis{_axis_label}",
            spawn=sim_utils.CylinderCfg(
                radius=_axis_r, height=_axis_len,
                rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=True, kinematic_enabled=True),
                collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=False),
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=_axis_color),
            ),
            init_state=RigidObjectCfg.InitialStateCfg(
                pos=(_mid[0], _mid[1], _mid[2]), rot=_rot_world),
        ))
    print(f"[INFO] Coordinate axes at robot base {tuple(_root)}: "
          f"红=X(前) 绿=Y(左) 蓝=Z(上)")


    obj_list: list[RigidObject] = []
    obj_prim_paths: list[str] = []
    obj_initial_positions: list[torch.Tensor] = []
    obj_names = [("cardboard_box", 0.22, 0.18, 0.12, 0.4, (0.2, 0.4, 0.8))]
    for i, (name, sx_size, sy_size, sz_size, mass, color) in enumerate(obj_names):
        opath = f"/World/Object_{i}"
        sx = table_pos[0] + 0.08
        sy = table_pos[1] + 0.05
        sz = table_surface_z + sz_size / 2.0 + 0.05
        obj = RigidObject(RigidObjectCfg(
            prim_path=opath,
            spawn=sim_utils.CuboidCfg(
                size=(sx_size, sy_size, sz_size),
                rigid_props=sim_utils.RigidBodyPropertiesCfg(
                    rigid_body_enabled=True, disable_gravity=False,
                    max_depenetration_velocity=MAX_DEPEN_VEL),
                mass_props=sim_utils.MassPropertiesCfg(mass=mass),
                collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True, contact_offset=0.008, rest_offset=0.001),
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=color, opacity=1.0),
            ),
            init_state=RigidObjectCfg.InitialStateCfg(pos=(sx, sy, sz)),
        ))
        obj_list.append(obj)
        obj_prim_paths.append(opath)
        obj_initial_positions.append(torch.tensor([sx, sy, sz], dtype=torch.float32))
        print(f"[INFO] Object '{name}' {sx_size}x{sy_size}x{sz_size}m at ({sx:.3f}, {sy:.3f}, {sz:.3f})")

    obj_frozen = [True] * len(obj_list)


    robot_prim_path = "/World/R1Ghand"
    usd_path = os.path.abspath(args_cli.usd)
    if not os.path.isfile(usd_path):
        raise FileNotFoundError(f"USD not found: {usd_path}")

    robot_cfg = ArticulationCfg(
        prim_path=robot_prim_path,
        spawn=sim_utils.UsdFileCfg(
            usd_path=usd_path, activate_contact_sensors=False,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
                max_depenetration_velocity=MAX_DEPEN_VEL),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=SOLVER_POS_ITER,
                solver_velocity_iteration_count=SOLVER_VEL_ITER),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=robot_root_pos, rot=robot_root_rot, joint_pos=initial_pose),
        actuators={
            "r1_arm": ImplicitActuatorCfg(
                joint_names_expr=[".*(shoulder|elbow|wrist_roll|waist).*"],
                stiffness=ARM_STIFFNESS, damping=ARM_DAMPING,
                effort_limit_sim=60.0, velocity_limit_sim=6.28),
            "left_hand": ImplicitActuatorCfg(
                joint_names_expr=["left_.*(thumb|index|middle|ring|little|ff_mcp).*"],
                stiffness=HAND_STIFFNESS, damping=HAND_DAMPING,
                armature=HAND_ARMATURE,
                effort_limit_sim=30.0, velocity_limit_sim=10.0),
            "right_hand": ImplicitActuatorCfg(
                joint_names_expr=["right_.*(thumb|index|middle|ring|little|ff_mcp).*"],
                stiffness=HAND_STIFFNESS, damping=HAND_DAMPING,
                armature=HAND_ARMATURE,
                effort_limit_sim=30.0, velocity_limit_sim=10.0),
        },
    )
    robot = Articulation(robot_cfg)


    print("[DEBUG] ===== Actuator-to-joint assignments =====")
    if hasattr(robot, 'actuators'):
        for act_name, act_obj in robot.actuators.items():
            indices = getattr(act_obj, 'joint_indices', [])
            names_at_indices = []
            joint_names_temp = list(robot.joint_names)
            for idx in indices:
                if idx < len(joint_names_temp):
                    names_at_indices.append(f"{idx}:{joint_names_temp[idx]}")
                else:
                    names_at_indices.append(f"{idx}:OUT_OF_RANGE")
            print(f"[DEBUG]   Actuator '{act_name}' → {len(indices)} joints: {names_at_indices[:5]}..."
                  if len(names_at_indices) > 5 else
                  f"[DEBUG]   Actuator '{act_name}' → {len(indices)} joints: {names_at_indices}")
    else:
        print("[DEBUG]   robot.actuators not available, trying alternative...")
    print("[DEBUG] ==========================================")


    setup_collision_properties(stage, robot_prim_path)
    sim.reset()
    setup_friction_materials(stage, robot_prim_path)
    if adjacent_pairs:
        pass

    n = robot.num_joints
    joint_names = list(robot.joint_names)
    device = robot.device
    print(f"[INFO] R1Ghand: {n} joints, device={device}")


    print("[DEBUG] ===== All joint names from articulation =====")
    for i, jn in enumerate(joint_names):
        print(f"[DEBUG]   [{i}] {jn}")
    print("[DEBUG] ============================================")
    for search_name in ["left_wrist_roll_joint", "right_wrist_roll_joint",
                        "left_wrist_roll", "right_wrist_roll",
                        "wrist_roll"]:
        found_idx = name_to_index(joint_names, search_name)
        print(f"[DEBUG] name_to_index('{search_name}') = {found_idx}")


    all_names = list(home_arm.keys()) + list(home_hand.keys()) + \
        list(cfg.get("hand_poses", {}).get("grasp", {}).keys())
    dof_name_map = build_dof_name_map(joint_names, all_names)
    print(f"[INFO] DOF name map: {len(dof_name_map)} entries")

    for key in ["left_wrist_roll_joint", "right_wrist_roll_joint"]:
        print(f"[DEBUG] dof_name_map['{key}'] = {dof_name_map.get(key, 'NOT FOUND')}")


    arm_joint_mask = torch.zeros(n, dtype=torch.bool, device=device)
    left_hand_mask = torch.zeros(n, dtype=torch.bool, device=device)
    right_hand_mask = torch.zeros(n, dtype=torch.bool, device=device)

    for i, jn in enumerate(joint_names):
        if any(x in jn for x in ("shoulder", "elbow", "wrist_roll", "waist")):
            arm_joint_mask[i] = True
        elif jn.startswith("left_"):
            left_hand_mask[i] = True
        elif jn.startswith("right_"):
            right_hand_mask[i] = True

    hand_joint_mask = left_hand_mask | right_hand_mask


    TELEPORT_NAMES = []
    for side in ("left_", "right_"):
        for name in ("ff_mcp_aa", "index_mcp"):
            TELEPORT_NAMES.append(side + name)
    TELEPORT_IDXS = [name_to_index(joint_names, n) for n in TELEPORT_NAMES]
    TELEPORT_IDXS = [i for i in TELEPORT_IDXS if i is not None]
    teleport_mask = torch.zeros(n, dtype=torch.bool, device=device)
    for idx in TELEPORT_IDXS:
        teleport_mask[idx] = True
    print(f"[FIX] Teleport joints: {TELEPORT_NAMES} → idxs={TELEPORT_IDXS}")
    print(f"[FIX] Teleport mask total: {teleport_mask.sum().item()} (will use teleport, not PD)")

    print(f"[INFO] Arm joints: {arm_joint_mask.sum().item()}, "
          f"Left hand: {left_hand_mask.sum().item()}, "
          f"Right hand: {right_hand_mask.sum().item()}")

    for i, jn in enumerate(joint_names):
        if "wrist_roll" in jn:
            print(f"[DEBUG] Mask check: [{i}] {jn} → arm={arm_joint_mask[i].item()}, "
                  f"left_hand={left_hand_mask[i].item()}, "
                  f"right_hand={right_hand_mask[i].item()}")

    current_target = make_pose_tensor(joint_names, initial_pose, device)
    current_target = apply_dip_coupling(current_target, joint_names,
                                        cfg.get("dip_coupling_ratio", CONFIG.physics.hand.dip_coupling_ratio))
    current_target = clamp_tensor(current_target, joint_names, limits)
    smooth_target = current_target.clone()

    def set_joints_instant(target):
        target = apply_dip_coupling(target, joint_names, cfg.get("dip_coupling_ratio", CONFIG.physics.hand.dip_coupling_ratio))
        target = clamp_tensor(target, joint_names, limits)
        t = target.contiguous().to(device)
        vel = torch.zeros_like(t)
        if hasattr(robot, "write_joint_position_to_sim"):
            robot.write_joint_position_to_sim(position=t)
            robot.write_joint_velocity_to_sim(velocity=vel)
        else:
            robot.write_joint_state_to_sim(t, vel)
        robot.set_joint_position_target(
            target=t)
        robot.write_data_to_sim()

    def set_joint_targets(target, hard_write=False, hand_teleport=False):
        target = apply_dip_coupling(target, joint_names, cfg.get("dip_coupling_ratio", CONFIG.physics.hand.dip_coupling_ratio))
        target = clamp_tensor(target, joint_names, limits)
        t = target.contiguous().to(device)
        if hard_write or hand_teleport:

            teleport_idxs = (list(TELEPORT_IDXS) +
                             [i for i in range(n) if hand_joint_mask[i].item() and i not in TELEPORT_IDXS])
            write_pos = robot.data.joint_pos.clone().to(device)
            write_vel = robot.data.joint_vel.clone().to(device)
            for idx in teleport_idxs:
                write_pos[0, idx] = t[0, idx]
                write_vel[0, idx] = 0.0
            if hasattr(robot, "write_joint_position_to_sim"):
                robot.write_joint_position_to_sim(position=write_pos)
                robot.write_joint_velocity_to_sim(velocity=write_vel)
            else:
                robot.write_joint_state_to_sim(write_pos, write_vel)
        elif TELEPORT_IDXS:

            write_pos = robot.data.joint_pos.clone().to(device)
            write_vel = robot.data.joint_vel.clone().to(device)
            for idx in TELEPORT_IDXS:
                write_pos[0, idx] = t[0, idx]
                write_vel[0, idx] = 0.0
            if hasattr(robot, "write_joint_position_to_sim"):
                robot.write_joint_position_to_sim(position=write_pos)
                robot.write_joint_velocity_to_sim(velocity=write_vel)
            else:
                robot.write_joint_state_to_sim(write_pos, write_vel)
        robot.set_joint_position_target(
            target=t)
        robot.write_data_to_sim()


    print("[INIT] Settling R1Ghand at home pose (30 frames)...")
    for _ in range(30):
        set_joints_instant(current_target)
        sim.step()
        robot.update(sim.get_physics_dt())
        for obj in obj_list:
            obj.update(sim.get_physics_dt())
        for tp in table_parts:
            tp.update(sim.get_physics_dt())

    actual = robot.data.joint_pos[0].cpu().numpy()
    write_ctrl(args_cli.control_file, {
        "mode": args_cli.mode,
        "joint_targets_by_index": {str(i): float(v) for i, v in enumerate(actual)},
        "dof_name_map": dof_name_map,
        "hand_preset": "open",
        "arm_preset": "home",
        "sim_phase": "running",
    })

    current_target = robot.data.joint_pos.clone().to(device)
    smooth_target = robot.data.joint_pos.clone().to(device)


    def _freeze_obj(idx: int):
        obj = obj_list[idx]
        pos = obj.data.root_link_pos_w.clone()
        quat = obj.data.root_link_quat_w.clone()
        obj.write_root_com_velocity_to_sim(torch.zeros((1, 6), dtype=torch.float32, device=device))
        obj.write_root_link_pose_to_sim(torch.cat([pos, quat], dim=1))

    def _unfreeze_obj(idx: int):
        obj_list[idx].write_root_com_velocity_to_sim(torch.zeros((1, 6), dtype=torch.float32, device=device))
        prim = stage.GetPrimAtPath(obj_prim_paths[idx])
        if prim and prim.IsValid():
            try:
                a = prim.GetAttribute("physxRigidBody:disableGravity")
                if not a or not a.IsValid():
                    a = prim.CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool)
                a.Set(False)
            except Exception:
                pass


    sim_grasp_state: dict = {"active": False, "side": "", "step": 0,
                              "open_pos": {}, "target_pos": {}, "blocked": set()}
    SIM_GRASP_SPEED = CONFIG.physics.grasp.speed
    SIM_GRASP_BLOCK_TOLERANCE = CONFIG.physics.grasp.block_tolerance

    curl_joints_map = {
        "left": list(CONFIG.assets.curl_left_joints),
        "right": list(CONFIG.assets.curl_right_joints),
    }

    def _start_sim_grasp(side: str):

        grasp_pose = cfg.get("hand_poses", {}).get("grasp", {})
        open_pose = cfg.get("hand_poses", {}).get("open", {})
        joints = curl_joints_map.get(side, [])
        sim_grasp_state["active"] = True
        sim_grasp_state["side"] = side
        sim_grasp_state["step"] = 0
        sim_grasp_state["blocked"] = set()
        sim_grasp_state["target_pos"] = {}
        sim_grasp_state["open_pos"] = {}
        for jn in joints:
            current = float(robot.data.joint_pos[0, name_to_index(joint_names, jn)])
            target = float(grasp_pose.get(jn, current))
            sim_grasp_state["open_pos"][jn] = current
            sim_grasp_state["target_pos"][jn] = target
        print(f"[SIM GRASP] {side} hand started, {len(joints)} joints")

    def _step_sim_grasp(target_tensor: torch.Tensor):

        if not sim_grasp_state["active"]:
            return False
        step = sim_grasp_state["step"]
        side = sim_grasp_state["side"]
        joints = curl_joints_map.get(side, [])
        all_done = True
        for jn in joints:
            idx = name_to_index(joint_names, jn)
            if idx is None or jn in sim_grasp_state["blocked"]:
                continue
            current = float(robot.data.joint_pos[0, idx])
            target = float(sim_grasp_state["target_pos"][jn])
            open_val = float(sim_grasp_state["open_pos"][jn])

            error = abs(target_tensor[0, idx].item() - current)
            if error > SIM_GRASP_BLOCK_TOLERANCE and step > 3:
                sim_grasp_state["blocked"].add(jn)

                target_tensor[0, idx] = current
                if step % 10 == 0:
                    print(f"[SIM GRASP] {jn} BLOCKED at pos={current:.3f}, err={error:.3f}")
                continue

            if abs(target - current) > 0.003:
                all_done = False
                new_target = open_val + (target - open_val) * min(1.0, step * 0.06)
                target_tensor[0, idx] = new_target
            else:
                sim_grasp_state["blocked"].add(jn)
        if all_done or step > CONFIG.physics.grasp.step_limit:
            print(f"[SIM GRASP] {side} grasp complete: {len(sim_grasp_state['blocked'])}/{len(joints)} blocked, step={step}")
            sim_grasp_state["active"] = False
            return False
        sim_grasp_state["step"] = step + 1
        return True

    frame = 0
    while simulation_app.is_running():

        obj_cmd = read_ctrl(args_cli.obj_control_file)
        if obj_cmd:
            oc = obj_cmd.get("command", "")
            oi = int(obj_cmd.get("object_index", 0))
            if 0 <= oi < len(obj_list):
                if oc == "freeze":
                    obj_frozen[oi] = True
                elif oc == "unfreeze":
                    obj_frozen[oi] = False
                    _unfreeze_obj(oi)
                elif oc == "reset":
                    obj_list[oi].write_root_link_pose_to_sim(torch.cat([
                        obj_initial_positions[oi].unsqueeze(0).to(device),
                        torch.tensor([[1, 0, 0, 0]], dtype=torch.float32, device=device)], dim=1))
                    obj_list[oi].write_root_com_velocity_to_sim(
                        torch.zeros((1, 6), dtype=torch.float32, device=device))
                    obj_frozen[oi] = True
            if oc:
                write_ctrl(args_cli.obj_control_file, {})

        cmd = read_ctrl(args_cli.control_file)
        mode = cmd.get("mode", args_cli.mode)


        if "joint_targets_by_index" in cmd:
            jt = cmd.get("joint_targets_by_index") or {}
            t = current_target.clone()

            wrist_targets_received = 0
            for s, v in jt.items():
                i = int(s)
                if 0 <= i < n:
                    t[0, i] = float(v)
                    if "wrist_roll" in joint_names[i]:
                        wrist_targets_received += 1
                        if frame % 60 == 0:
                            print(f"[DEBUG] Wrist target: [{i}] {joint_names[i]} = {float(v):.4f}")
            if wrist_targets_received > 0 and frame % 120 == 0:
                print(f"[DEBUG] Frame {frame}: received {wrist_targets_received} wrist target(s)")
            t = apply_dip_coupling(t, joint_names, cfg.get("dip_coupling_ratio", CONFIG.physics.hand.dip_coupling_ratio))
            t = clamp_tensor(t, joint_names, limits)
            smooth_target[0, arm_joint_mask] = (
                smooth_target[0, arm_joint_mask] +
                SMOOTH_ALPHA_ARM * (t[0, arm_joint_mask] - smooth_target[0, arm_joint_mask]))
            smooth_target[0, hand_joint_mask] = (
                smooth_target[0, hand_joint_mask] +
                SMOOTH_ALPHA_SLIDER * (t[0, hand_joint_mask] - smooth_target[0, hand_joint_mask]))
            current_target = smooth_target.clone()
        else:
            hp, ap = cmd.get("hand_preset"), cmd.get("arm_preset")
            if hp or ap:
                pose = {}
                arm_poses_dict = cfg.get("arm_poses", {})
                hand_poses_dict = cfg.get("hand_poses", {})
                if ap and ap in arm_poses_dict:
                    pose.update(arm_poses_dict[ap])
                if hp and hp in hand_poses_dict:
                    pose.update(hand_poses_dict[hp])
                if pose:
                    t = make_pose_tensor(joint_names, pose, device)
                    t = apply_dip_coupling(t, joint_names, cfg.get("dip_coupling_ratio", CONFIG.physics.hand.dip_coupling_ratio))
                    t = clamp_tensor(t, joint_names, limits)
                    smooth_target = smooth_target + SMOOTH_ALPHA_PRESET * (t - smooth_target)
                    current_target = smooth_target.clone()

        hand_teleport = cmd.get("hand_teleport", False)


        sim_grasp_cmd = cmd.get("sim_grasp", "")
        if sim_grasp_cmd and not sim_grasp_state["active"]:
            _start_sim_grasp(sim_grasp_cmd)

            ctrl = read_ctrl(args_cli.control_file)
            ctrl["sim_grasp"] = ""
            write_ctrl(args_cli.control_file, ctrl)
        if sim_grasp_state["active"]:
            _step_sim_grasp(current_target)

        set_joint_targets(current_target, hand_teleport=hand_teleport)


        for i, frozen in enumerate(obj_frozen):
            if frozen:
                _freeze_obj(i)

        if frame % 5 == 0:
            write_state(joint_names, robot.data.joint_pos, args_cli.state_file)
            co = read_ctrl(args_cli.control_file)
            co["sim_phase"] = "running"
            write_ctrl(args_cli.control_file, co)

            obj_states = []
            for i, obj in enumerate(obj_list):
                op = obj.data.root_link_pos_w[0].cpu().numpy()
                obj_states.append({"index": i, "position": [float(op[0]), float(op[1]), float(op[2])], "frozen": obj_frozen[i]})
            write_ctrl(args_cli.obj_state_file, {"objects": obj_states, "frame": frame})

        sim.step()
        robot.update(sim.get_physics_dt())
        for obj in obj_list:
            obj.update(sim.get_physics_dt())
        for tp in table_parts:
            tp.update(sim.get_physics_dt())

        if frame > 0 and frame % 120 == 0:
            pos_np = robot.data.joint_pos[0].cpu().numpy()
            tgt_np = current_target[0].cpu().numpy()
            print(f"[R1Ghand] f={frame} | {len(pos_np)} joints | "
                  f"arm joints: {arm_joint_mask.sum().item()}")

            for idx in [10, 11]:
                jn = joint_names[idx] if idx < len(joint_names) else "?"
                print(f"[DEBUG] [{idx}] {jn}: pos={pos_np[idx]:.6f}, target={tgt_np[idx]:.6f}, "
                      f"arm_mask={arm_joint_mask[idx].item()}")

        frame += 1

    simulation_app.close()


if __name__ == "__main__":
    main()

