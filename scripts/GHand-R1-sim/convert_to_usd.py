#!/usr/bin/env python3

from __future__ import annotations

import argparse
import os
from pathlib import Path

from isaaclab.app import AppLauncher

PACKAGE_ROOT = Path(__file__).resolve().parents[2]

parser = argparse.ArgumentParser(description="Convert R1Ghand URDF to USD")
parser.add_argument("--urdf", type=str,
                    default=str(PACKAGE_ROOT / "urdf/R1Ghand.urdf"))
parser.add_argument("--usd-dir", type=str,
                    default=str(PACKAGE_ROOT / "usd"))
parser.add_argument("--collision", type=str, default="ConvexDecomposition",
                    choices=["ConvexDecomposition", "ConvexHull",
                             "BoundingSphere", "BoundingCube"])
parser.add_argument("--self-collision", action="store_true", default=True)
parser.add_argument("--fix-base", action="store_true", default=True)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import carb
from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg
from isaaclab.utils.assets import check_file_path
from isaaclab.utils.dict import print_dict


def main() -> None:
    urdf_path = os.path.abspath(args_cli.urdf)
    if not check_file_path(urdf_path):
        raise ValueError(f"URDF not found: {urdf_path}")

    usd_dir = os.path.abspath(args_cli.usd_dir)
    os.makedirs(usd_dir, exist_ok=True)

    cfg = UrdfConverterCfg(
        asset_path=urdf_path,
        usd_dir=usd_dir,
        fix_base=args_cli.fix_base,
        merge_fixed_joints=False,
        force_usd_conversion=True,
        self_collision=args_cli.self_collision,
        collision_type=args_cli.collision.replace(
            "ConvexDecomposition", "Convex Decomposition"),
        ros_package_paths=[{"name": "R1Ghand", "path": str(PACKAGE_ROOT)}],
        joint_drive=None,
    )

    print("-" * 80)
    print(f"Input URDF: {urdf_path}")
    print_dict(cfg.to_dict(), nesting=0)
    print("-" * 80)

    converter = UrdfConverter(cfg)
    print(f"Generated USD: {converter.usd_path}")
    print("-" * 80)

    carb_settings_iface = carb.settings.get_settings()
    local_gui = carb_settings_iface.get("/app/window/enabled")
    livestream_gui = carb_settings_iface.get("/app/livestream/enabled")
    if local_gui or livestream_gui:
        import omni.usd
        import omni.kit.app
        omni.usd.get_context().open_stage(converter.usd_path)
        app = omni.kit.app.get_app_interface()
        import contextlib
        with contextlib.suppress(KeyboardInterrupt):
            for _ in range(300):
                app.update()

    simulation_app.close()


if __name__ == "__main__":
    main()

