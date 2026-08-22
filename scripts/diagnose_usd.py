#!/usr/bin/env python3

from __future__ import annotations

import argparse
from pathlib import Path

from isaaclab.app import AppLauncher

PACKAGE_ROOT = Path(__file__).resolve().parents[1]

parser = argparse.ArgumentParser()
parser.add_argument("--usd", type=str,
                    default=str(PACKAGE_ROOT / "usd/v2/R1Ghand.usda"))
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import omni.usd
from pxr import Usd, UsdGeom

stage = Usd.Stage.Open(args_cli.usd)
if not stage:
    print(f"ERROR: Cannot open {args_cli.usd}")
    simulation_app.close()
    exit(1)

print(f"Stage: {args_cli.usd}")
print(f"Root prim: {stage.GetDefaultPrim().GetPath()}")


left_prims = []
right_prims = []
left_meshes = []
right_meshes = []

for prim in Usd.PrimRange(stage.GetDefaultPrim()):
    name = prim.GetName()
    path = str(prim.GetPath())

    if name.startswith("left_"):
        left_prims.append(path)
    elif name.startswith("right_"):
        right_prims.append(path)


    if prim.IsA(UsdGeom.Mesh):
        mesh = UsdGeom.Mesh(prim)

        points_attr = mesh.GetPointsAttr()
        if points_attr:
            points = points_attr.Get()
            pt_count = len(points) if points else 0
        else:
            pt_count = 0

        if "left_" in str(prim.GetPath()).lower():
            left_meshes.append((path, pt_count))
        elif "right_" in str(prim.GetPath()).lower():
            right_meshes.append((path, pt_count))

print(f"\n=== Left prims ({len(left_prims)}) ===")
for p in left_prims[:30]:
    print(f"  {p}")
if len(left_prims) > 30:
    print(f"  ... and {len(left_prims) - 30} more")

print(f"\n=== Right prims ({len(right_prims)}) ===")
for p in right_prims[:30]:
    print(f"  {p}")
if len(right_prims) > 30:
    print(f"  ... and {len(right_prims) - 30} more")

print(f"\n=== Left meshes ({len(left_meshes)}) ===")
for path, pts in left_meshes:
    print(f"  {path}: {pts} points")

print(f"\n=== Right meshes ({len(right_meshes)}) ===")
for path, pts in right_meshes:
    print(f"  {path}: {pts} points")


zero_left = [(p, c) for p, c in left_meshes if c == 0]
zero_right = [(p, c) for p, c in right_meshes if c == 0]

if zero_left:
    print(f"\n*** WARNING: {len(zero_left)} left meshes have ZERO points! ***")
    for p, c in zero_left:
        print(f"  {p}")
if zero_right:
    print(f"\n*** WARNING: {len(zero_right)} right meshes have ZERO points! ***")
    for p, c in zero_right:
        print(f"  {p}")


print(f"\n=== SUMMARY ===")
print(f"Left:  {len(left_prims)} prims, {len(left_meshes)} meshes")
print(f"Right: {len(right_prims)} prims, {len(right_meshes)} meshes")
print(f"Zero-point meshes — Left: {len(zero_left)}, Right: {len(zero_right)}")

simulation_app.close()

