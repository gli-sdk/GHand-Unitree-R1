from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml


@dataclass(frozen=True)
class PackagePaths:
    poses_yaml: Path
    usd: Path
    urdf: Path
    ik_urdf: Path
    ik_urdf_dir: Path
    hw_config: Path
    recordings_real: Path
    recordings_sim: Path
    ik_cache: Path
    ik_casadi_cache: Path
    ik_xr_cache: Path
    run_glove_sh: Path
    run_pico_dual_bridge_sh: Path


@dataclass(frozen=True)
class RuntimePaths:
    control_file: Path
    state_file: Path
    object_control_file: Path
    object_state_file: Path
    home_q_file: Path


@dataclass(frozen=True)
class PicoPaths:
    state_file: Path
    cmd_file: Path


@dataclass(frozen=True)
class GlovePaths:
    state_file: Path


@dataclass(frozen=True)
class SdkPaths:
    unitree_sdk2: Path
    adaptive_grasp_src: Path
    manus_bin: Path
    manus_build_dir: Path
    qnbot_bin: Path


@dataclass(frozen=True)
class PathsConfig:
    package: PackagePaths
    runtime: RuntimePaths
    pico: PicoPaths
    glove: GlovePaths
    sdk: SdkPaths


@dataclass(frozen=True)
class ShmConfig:
    cmd_name: str
    state_name: str
    cmd_size: int
    state_size: int
    diag_name: str
    diag_size: int
    joint_count: int
    joint_idx: dict[str, int]


@dataclass(frozen=True)
class HardwareConfig:
    tpdo_sizes: tuple[int, ...]
    adapter: str
    slave_offset: int
    joint_base_to_ghand_id: dict[str, int]
    ghand_id_to_base: dict[int, str]
    hw_limits_deg: dict[str, tuple[float, float]]
    shm: ShmConfig


@dataclass(frozen=True)
class PicoTeleopConfig:
    pc_ip: str
    target_ip: str
    service_port: int
    pico_root: str
    grip_press_threshold: float
    grip_release_threshold: float
    tracking_timeout: float
    print_interval: float
    both_arm_delay: float


@dataclass(frozen=True)
class GloveTeleopConfig:
    stale_timeout: float
    write_period: float


@dataclass(frozen=True)
class ManusTeleopConfig:
    udp_ports: dict[str, int]
    viewer_ports: dict[str, int]
    viewer_exe: str
    viewer_urdf_left: str
    viewer_urdf_right: str


@dataclass(frozen=True)
class QnTeleopConfig:
    glove_udp_ip: str
    glove_udp_port: int


@dataclass(frozen=True)
class TeleopConfig:
    pico: PicoTeleopConfig
    glove: GloveTeleopConfig
    manus: ManusTeleopConfig
    qnbot: QnTeleopConfig


@dataclass(frozen=True)
class GainsConfig:
    arm_stiffness: float
    arm_damping: float
    hand_stiffness: float
    hand_damping: float
    hand_armature: float


@dataclass(frozen=True)
class FrictionConfig:
    static: float
    dynamic: float
    restitution: float


@dataclass(frozen=True)
class SmoothingConfig:
    alpha_slider: float
    alpha_arm: float
    alpha_preset: float


@dataclass(frozen=True)
class SolverConfig:
    max_depenetration_velocity: float
    position_iterations: int
    velocity_iterations: int


@dataclass(frozen=True)
class HandPhysicsConfig:
    dip_coupling_ratio: float
    dip_to_pip: dict[str, str]


@dataclass(frozen=True)
class GraspConfig:
    speed: float
    block_tolerance: float
    step_limit: int


@dataclass(frozen=True)
class TableConfig:
    top_size: tuple[float, float, float]
    leg_radius: float
    offset_x: float
    surface_drop: float


@dataclass(frozen=True)
class PhysicsConfig:
    gains: GainsConfig
    friction: FrictionConfig
    smoothing: SmoothingConfig
    solver: SolverConfig
    hand: HandPhysicsConfig
    grasp: GraspConfig
    table: TableConfig
    extra_adjacent_pairs: tuple[tuple[str, str], ...]


@dataclass(frozen=True)
class IkConfig:
    arm_lower: tuple[float, ...]
    arm_upper: tuple[float, ...]
    soft_lower: tuple[float, ...]
    soft_upper: tuple[float, ...]
    elbow_ref_left: tuple[float, float, float]
    elbow_ref_right: tuple[float, float, float]
    elbow_guide_weight: float
    soft_limit_weight: float
    pos_gain: float
    rot_gain: float
    shoulder_yaw_clip: float
    rot_pitch_yaw_keep: float
    elbow_lower_limit: float
    elbow_bend_min: float
    elbow_bend_weight: float
    deadzone_pos_m: float
    deadzone_rot_rad: float
    human_arm_length: float
    robot_arm_length: float
    delta_scale: float
    ee_offset_x: float
    reach_offset_x: float
    touch_offset_x: float
    waist_yaw_limit: float


@dataclass(frozen=True)
class AssetsConfig:
    arm10_joints: tuple[str, ...]
    hand_base_joints: tuple[str, ...]
    hand_left_joints: tuple[str, ...]
    hand_right_joints: tuple[str, ...]
    curl_left_joints: tuple[str, ...]
    curl_right_joints: tuple[str, ...]
    glove_mirror_joints: tuple[str, ...]
    glove_input_aliases: dict[str, str]
    manus_active_joints: tuple[tuple[int, str], ...]


@dataclass(frozen=True)
class R1GConfig:
    paths: PathsConfig
    hardware: HardwareConfig
    teleop: TeleopConfig
    physics: PhysicsConfig
    ik: IkConfig
    assets: AssetsConfig


def load_yaml(path: Path) -> dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)
    return data or {}


def _limits(data: dict[str, Any]) -> dict[str, tuple[float, float]]:
    return {str(k): (float(v[0]), float(v[1])) for k, v in data.items()}


def _resolve(package_root: Path, value: str) -> Path:
    path = Path(value).expanduser()
    return path if path.is_absolute() else package_root / path


def load_config(config_dir: Path | None = None) -> R1GConfig:
    config_dir = config_dir or Path(__file__).resolve().parent
    package_root = config_dir.parent

    paths = load_yaml(config_dir / "paths.yaml")
    hardware = load_yaml(config_dir / "hardware.yaml")
    teleop = load_yaml(config_dir / "teleop.yaml")
    physics = load_yaml(config_dir / "physics.yaml")
    ik = load_yaml(config_dir / "ik.yaml")
    assets = load_yaml(config_dir / "assets.yaml")

    package = paths["package"]
    runtime = paths["runtime"]
    pico = paths["pico"]
    glove = paths["glove"]
    sdk = paths["sdk"]

    shm = hardware["shm"]
    phys_hand = physics["hand"]
    phys_grasp = physics["grasp"]
    phys_table = physics["table"]
    teleop_pico = teleop["pico"]
    teleop_glove = teleop["glove"]
    teleop_manus = teleop["manus"]
    teleop_qnbot = teleop.get("qnbot", {})

    joint_base_to_ghand_id = {
        str(k): int(v) for k, v in hardware["joint_base_to_ghand_id"].items()
    }

    return R1GConfig(
        paths=PathsConfig(
            package=PackagePaths(
                poses_yaml=_resolve(package_root, package["poses_yaml"]),
                usd=_resolve(package_root, package["usd"]),
                urdf=_resolve(package_root, package["urdf"]),
                ik_urdf=_resolve(package_root, package["ik_urdf"]),
                ik_urdf_dir=_resolve(package_root, package["ik_urdf_dir"]),
                hw_config=_resolve(package_root, package["hw_config"]),
                recordings_real=_resolve(package_root, package["recordings_real"]),
                recordings_sim=_resolve(package_root, package["recordings_sim"]),
                ik_cache=_resolve(package_root, package["ik_cache"]),
                ik_casadi_cache=_resolve(package_root, package["ik_casadi_cache"]),
                ik_xr_cache=_resolve(package_root, package["ik_xr_cache"]),
                run_glove_sh=_resolve(package_root, package["run_glove_sh"]),
                run_pico_dual_bridge_sh=_resolve(
                    package_root, package["run_pico_dual_bridge_sh"]
                ),
            ),
            runtime=RuntimePaths(
                control_file=_resolve(package_root, runtime["control_file"]),
                state_file=_resolve(package_root, runtime["state_file"]),
                object_control_file=_resolve(package_root, runtime["object_control_file"]),
                object_state_file=_resolve(package_root, runtime["object_state_file"]),
                home_q_file=_resolve(package_root, runtime["home_q_file"]),
            ),
            pico=PicoPaths(
                state_file=_resolve(package_root, pico["state_file"]),
                cmd_file=_resolve(package_root, pico["cmd_file"]),
            ),
            glove=GlovePaths(
                state_file=_resolve(package_root, glove["state_file"]),
            ),
            sdk=SdkPaths(
                unitree_sdk2=_resolve(package_root, sdk["unitree_sdk2"]),
                adaptive_grasp_src=_resolve(package_root, sdk["adaptive_grasp_src"]),
                manus_bin=_resolve(package_root, sdk["manus_bin"]),
                manus_build_dir=_resolve(package_root, sdk["manus_build_dir"]),
                qnbot_bin=_resolve(package_root, sdk["qnbot_bin"]),
            ),
        ),
        hardware=HardwareConfig(
            tpdo_sizes=tuple(int(x) for x in hardware["tpdo_sizes"]),
            adapter=str(hardware["adapter"]),
            slave_offset=int(hardware["slave_offset"]),
            joint_base_to_ghand_id=joint_base_to_ghand_id,
            ghand_id_to_base={
                joint_base_to_ghand_id[base]: base
                for base in assets["hand_base_joints"]
                if base in joint_base_to_ghand_id
            },
            hw_limits_deg=_limits(hardware["hw_limits_deg"]),
            shm=ShmConfig(
                cmd_name=str(shm["cmd_name"]),
                state_name=str(shm["state_name"]),
                cmd_size=int(shm["cmd_size"]),
                state_size=int(shm["state_size"]),
                diag_name=str(shm["diag_name"]),
                diag_size=int(shm["diag_size"]),
                joint_count=int(shm["joint_count"]),
                joint_idx={str(k): int(v) for k, v in shm["joint_idx"].items()},
            ),
        ),
        teleop=TeleopConfig(
            pico=PicoTeleopConfig(
                pc_ip=str(teleop_pico["pc_ip"]),
                target_ip=str(teleop_pico["target_ip"]),
                service_port=int(teleop_pico["service_port"]),
                pico_root=str(teleop_pico["pico_root"]),
                grip_press_threshold=float(teleop_pico["grip_press_threshold"]),
                grip_release_threshold=float(teleop_pico["grip_release_threshold"]),
                tracking_timeout=float(teleop_pico["tracking_timeout"]),
                print_interval=float(teleop_pico["print_interval"]),
                both_arm_delay=float(teleop_pico["both_arm_delay"]),
            ),
            glove=GloveTeleopConfig(
                stale_timeout=float(teleop_glove["stale_timeout"]),
                write_period=float(teleop_glove["write_period"]),
            ),
            manus=ManusTeleopConfig(
                udp_ports={
                    str(k): int(v) for k, v in teleop_manus["udp_ports"].items()
                },
                viewer_ports={
                    str(k): int(v) for k, v in teleop_manus["viewer_ports"].items()
                },
                viewer_exe=str(_resolve(package_root, teleop_manus["viewer_exe"])),
                viewer_urdf_left=str(_resolve(package_root, teleop_manus["viewer_urdf_left"])),
                viewer_urdf_right=str(_resolve(package_root, teleop_manus["viewer_urdf_right"])),
            ),
            qnbot=QnTeleopConfig(
                glove_udp_ip=str(teleop_qnbot.get("glove_udp_ip", "0.0.0.0")),
                glove_udp_port=int(teleop_qnbot.get("glove_udp_port", 8080)),
            ),
        ),
        physics=PhysicsConfig(
            gains=GainsConfig(
                arm_stiffness=float(physics["gains"]["arm_stiffness"]),
                arm_damping=float(physics["gains"]["arm_damping"]),
                hand_stiffness=float(physics["gains"]["hand_stiffness"]),
                hand_damping=float(physics["gains"]["hand_damping"]),
                hand_armature=float(physics["gains"]["hand_armature"]),
            ),
            friction=FrictionConfig(
                static=float(physics["friction"]["static"]),
                dynamic=float(physics["friction"]["dynamic"]),
                restitution=float(physics["friction"]["restitution"]),
            ),
            smoothing=SmoothingConfig(
                alpha_slider=float(physics["smoothing"]["alpha_slider"]),
                alpha_arm=float(physics["smoothing"]["alpha_arm"]),
                alpha_preset=float(physics["smoothing"]["alpha_preset"]),
            ),
            solver=SolverConfig(
                max_depenetration_velocity=float(
                    physics["solver"]["max_depenetration_velocity"]
                ),
                position_iterations=int(physics["solver"]["position_iterations"]),
                velocity_iterations=int(physics["solver"]["velocity_iterations"]),
            ),
            hand=HandPhysicsConfig(
                dip_coupling_ratio=float(phys_hand["dip_coupling_ratio"]),
                dip_to_pip={
                    str(k): str(v) for k, v in phys_hand["dip_to_pip"].items()
                },
            ),
            grasp=GraspConfig(
                speed=float(phys_grasp["speed"]),
                block_tolerance=float(phys_grasp["block_tolerance"]),
                step_limit=int(phys_grasp["step_limit"]),
            ),
            table=TableConfig(
                top_size=tuple(float(v) for v in phys_table["top_size"]),
                leg_radius=float(phys_table["leg_radius"]),
                offset_x=float(phys_table["offset_x"]),
                surface_drop=float(phys_table["surface_drop"]),
            ),
            extra_adjacent_pairs=tuple(
                (str(a), str(b)) for a, b in physics["extra_adjacent_pairs"]
            ),
        ),
        ik=IkConfig(
            arm_lower=tuple(float(v) for v in ik["arm_lower"]),
            arm_upper=tuple(float(v) for v in ik["arm_upper"]),
            soft_lower=tuple(float(v) for v in ik["soft_lower"]),
            soft_upper=tuple(float(v) for v in ik["soft_upper"]),
            elbow_ref_left=tuple(float(v) for v in ik["elbow_ref_left"]),
            elbow_ref_right=tuple(float(v) for v in ik["elbow_ref_right"]),
            elbow_guide_weight=float(ik["elbow_guide_weight"]),
            soft_limit_weight=float(ik["soft_limit_weight"]),
            pos_gain=float(ik["pos_gain"]),
            rot_gain=float(ik["rot_gain"]),
            shoulder_yaw_clip=float(ik["shoulder_yaw_clip"]),
            rot_pitch_yaw_keep=float(ik["rot_pitch_yaw_keep"]),
            elbow_lower_limit=float(ik["elbow_lower_limit"]),
            elbow_bend_min=float(ik["elbow_bend_min"]),
            elbow_bend_weight=float(ik["elbow_bend_weight"]),
            deadzone_pos_m=float(ik["deadzone_pos_m"]),
            deadzone_rot_rad=float(ik["deadzone_rot_rad"]),
            human_arm_length=float(ik["human_arm_length"]),
            robot_arm_length=float(ik["robot_arm_length"]),
            delta_scale=float(ik["delta_scale"]),
            ee_offset_x=float(ik["ee_offset_x"]),
            reach_offset_x=float(ik["reach_offset_x"]),
            touch_offset_x=float(ik["touch_offset_x"]),
            waist_yaw_limit=float(ik["waist_yaw_limit"]),
        ),
        assets=AssetsConfig(
            arm10_joints=tuple(str(v) for v in assets["arm10_joints"]),
            hand_base_joints=tuple(str(v) for v in assets["hand_base_joints"]),
            hand_left_joints=tuple(str(v) for v in assets["hand_left_joints"]),
            hand_right_joints=tuple(str(v) for v in assets["hand_right_joints"]),
            curl_left_joints=tuple(str(v) for v in assets["curl_left_joints"]),
            curl_right_joints=tuple(str(v) for v in assets["curl_right_joints"]),
            glove_mirror_joints=tuple(str(v) for v in assets["glove_mirror_joints"]),
            glove_input_aliases={
                str(k): str(v) for k, v in assets["glove_input_aliases"].items()
            },
            manus_active_joints=tuple(
                (int(i), str(n)) for i, n in assets["manus_active_joints"]
            ),
        ),
    )
