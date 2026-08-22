#!/usr/bin/env python3


from __future__ import annotations

import argparse
import re
import xml.etree.ElementTree as ET
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]


LEFT_HAND_MOUNT_XYZ = (0.0, 0.0, 0.0)
LEFT_HAND_MOUNT_RPY = (0.0, 1.5708, 0.0)

RIGHT_HAND_MOUNT_XYZ = (0.0, 0.0, 0.0)
RIGHT_HAND_MOUNT_RPY = (0.0, -1.5708, 3.14159)


HAND_EFFORT = 100.0
HAND_VELOCITY = 100.0


HAND_LEFT_MESH_REPLACEMENTS = [
    ("package://RMGhand/meshes/hand/left/", "package://R1Ghand/meshes/hand/left/"),
    ("package://ghand_description/meshes/hands/visual/left/",
     "package://R1Ghand/meshes/hand/left/"),
]
HAND_RIGHT_MESH_REPLACEMENTS = [
    ("package://RMGhand/meshes/hand/right/", "package://R1Ghand/meshes/hand/right/"),
    ("package://ghand_description/meshes/hands/visual/right/",
     "package://R1Ghand/meshes/hand/right/"),
]

R1_MESH_REPLACEMENTS = [
    ("meshes/", "package://R1Ghand/meshes/r1/"),
]

HAND_LEFT_PREFIX = "left_"
HAND_RIGHT_PREFIX = "right_"


R1_UPPER_JOINTS = [
    "waist_roll_joint", "waist_yaw_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint", "left_elbow_joint", "left_wrist_roll_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_joint", "right_wrist_roll_joint",
]


def indent(elem: ET.Element, level: int = 0) -> None:
    i = "\n" + "  " * level
    if len(elem):
        if not elem.text or not elem.text.strip():
            elem.text = i + "  "
        if not elem.tail or not elem.tail.strip():
            elem.tail = i
        for child in elem:
            indent(child, level + 1)
        if len(elem) and (not elem[-1].tail or not elem[-1].tail.strip()):
            elem[-1].tail = i
    else:
        if level and (not elem.tail or not elem.tail.strip()):
            elem.tail = i


def prefix_all_names(text: str, prefix: str) -> str:


    name_pattern = re.compile(r'name="([^"]+)"')
    all_names = set(name_pattern.findall(text))


    link_ref_pattern = re.compile(r'link="([^"]+)"')
    all_names.update(link_ref_pattern.findall(text))


    for name in sorted(all_names, key=len, reverse=True):

        if name.startswith(prefix):
            continue
        new_name = prefix + name

        text = re.sub(rf'\bname="{name}"', f'name="{new_name}"', text)

        text = re.sub(rf'\blink="{name}"', f'link="{new_name}"', text)

    return text


def load_hand_urdf(path: Path, mesh_replacements: list, prefix: str) -> ET.Element:

    text = path.read_text(encoding="utf-8")
    for old_pat, new_pat in mesh_replacements:
        text = text.replace(old_pat, new_pat)

    text = prefix_all_names(text, prefix)
    return ET.fromstring(text)


def patch_hand_limits(root: ET.Element) -> None:

    for joint in root.findall("joint"):
        limit = joint.find("limit")
        if limit is None:
            continue
        limit.set("effort", str(HAND_EFFORT))
        limit.set("velocity", str(HAND_VELOCITY))


def build_merged_urdf(output_path: Path | None = None) -> ET.Element:


    r1_path = PKG_ROOT / "urdf" / "r1_upper.urdf"
    r1_text = r1_path.read_text(encoding="utf-8")
    for old, new in R1_MESH_REPLACEMENTS:
        r1_text = r1_text.replace(old, new)
    r1_root = ET.fromstring(r1_text)


    left_path = PKG_ROOT / "urdf" / "ghand5_left.urdf"
    left_root = load_hand_urdf(left_path, HAND_LEFT_MESH_REPLACEMENTS,
                               HAND_LEFT_PREFIX)
    patch_hand_limits(left_root)


    right_path = PKG_ROOT / "urdf" / "ghand5_right.urdf"
    right_root = load_hand_urdf(right_path, HAND_RIGHT_MESH_REPLACEMENTS,
                                HAND_RIGHT_PREFIX)
    patch_hand_limits(right_root)


    out_root = ET.Element("robot", {"name": "R1Ghand"})


    for elem in r1_root:
        if elem.tag in ("link", "joint", "material", "gazebo"):
            out_root.append(elem)


    lh_mount = ET.SubElement(out_root, "joint",
                             {"name": "left_hand_mount", "type": "fixed"})
    ET.SubElement(lh_mount, "origin", {
        "xyz": f"{LEFT_HAND_MOUNT_XYZ[0]} {LEFT_HAND_MOUNT_XYZ[1]} {LEFT_HAND_MOUNT_XYZ[2]}",
        "rpy": f"{LEFT_HAND_MOUNT_RPY[0]} {LEFT_HAND_MOUNT_RPY[1]} {LEFT_HAND_MOUNT_RPY[2]}",
    })
    ET.SubElement(lh_mount, "parent", {"link": "left_wrist_roll_link"})
    ET.SubElement(lh_mount, "child", {"link": "left_base_link"})


    for elem in left_root:
        if elem.tag in ("link", "joint", "material"):
            out_root.append(elem)


    rh_mount = ET.SubElement(out_root, "joint",
                             {"name": "right_hand_mount", "type": "fixed"})
    ET.SubElement(rh_mount, "origin", {
        "xyz": f"{RIGHT_HAND_MOUNT_XYZ[0]} {RIGHT_HAND_MOUNT_XYZ[1]} {RIGHT_HAND_MOUNT_XYZ[2]}",
        "rpy": f"{RIGHT_HAND_MOUNT_RPY[0]} {RIGHT_HAND_MOUNT_RPY[1]} {RIGHT_HAND_MOUNT_RPY[2]}",
    })
    ET.SubElement(rh_mount, "parent", {"link": "right_wrist_roll_link"})
    ET.SubElement(rh_mount, "child", {"link": "right_base_link"})


    for elem in right_root:
        if elem.tag in ("link", "joint", "material"):
            out_root.append(elem)


    indent(out_root)
    tree = ET.ElementTree(out_root)

    if output_path is None:
        output_path = PKG_ROOT / "urdf" / "R1Ghand.urdf"

    output_path.parent.mkdir(parents=True, exist_ok=True)
    tree.write(output_path, encoding="utf-8", xml_declaration=True)


    n_joints = len(out_root.findall(".//joint"))
    n_links = len(out_root.findall(".//link"))
    print(f"[INFO] Wrote merged R1Ghand URDF: {output_path}")
    print(f"[INFO]   {n_links} links, {n_joints} joints")
    print(f"[INFO]   Left  hand mount: xyz={LEFT_HAND_MOUNT_XYZ} rpy={LEFT_HAND_MOUNT_RPY}")
    print(f"[INFO]   Right hand mount: xyz={RIGHT_HAND_MOUNT_XYZ} rpy={RIGHT_HAND_MOUNT_RPY}")

    return out_root


def main() -> None:
    parser = argparse.ArgumentParser(description="Build merged R1Ghand URDF")
    parser.add_argument("--out", type=Path,
                        default=PKG_ROOT / "urdf" / "R1Ghand.urdf")
    args = parser.parse_args()
    build_merged_urdf(args.out)


if __name__ == "__main__":
    main()

