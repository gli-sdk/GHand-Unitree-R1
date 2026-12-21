#!/usr/bin/env python3

from pathlib import Path
from xml.etree import ElementTree as ET
import copy
import sys

PKG = Path(__file__).resolve().parents[2]

def _tag(elem):
    return elem.tag.split('}')[-1] if '}' in elem.tag else elem.tag

def indent(elem, level=0):
    i = '\n' + '  ' * level
    if len(elem):
        if not elem.text or not elem.text.strip():
            elem.text = i + '  '
        if not elem.tail or not elem.tail.strip():
            elem.tail = i
        for child in elem:
            indent(child, level + 1)
        if len(elem) and (elem[-1].tail or '') and not (elem[-1].tail or '').strip():
            elem[-1].tail = i
        elif len(elem) and not elem[-1].tail:
            elem[-1].tail = i
    else:
        if level and (not elem.tail or not elem.tail.strip()):
            elem.tail = i

def find_elem(root, tag_name):
    for e in root.iter():
        if _tag(e) == tag_name:
            return e
    return None

def find_body(root, name):
    for b in root.iter():
        if _tag(b) == 'body' and b.get('name') == name:
            return b
    return None

def prefix_names(body, prefix):

    n = body.get('name')
    if n:
        body.set('name', prefix + n)
    for child in body:
        ct = _tag(child)
        if ct == 'body':
            prefix_names(child, prefix)
        elif ct == 'joint':
            jn = child.get('name')
            if jn:
                child.set('name', prefix + jn)

def mirror_y_pos(body):
    pos = body.get('pos')
    if pos:
        p = pos.split()
        if len(p) >= 2:
            p[1] = str(-float(p[1]))
            body.set('pos', ' '.join(p))
    for child in body:
        if _tag(child) == 'body':
            mirror_y_pos(child)

def clone_children(from_elem, to_elem):

    for child in list(from_elem):
        from_elem.remove(child)
        to_elem.append(child)

def main():

    r1_path = PKG / 'mjcf' / 'r1_upper.xml'
    r1_text = r1_path.read_text()
    r1_text = r1_text.replace('../meshes/r1/', 'meshes/r1/')
    r1 = ET.fromstring(r1_text)


    lh_path = PKG / 'urdf' / 'ghand5_left.mjcf'
    lh = ET.fromstring(lh_path.read_text())


    l_wrist = find_body(r1, 'left_wrist_roll_link')
    r_wrist = find_body(r1, 'right_wrist_roll_link')
    r1_actuator = find_elem(r1, 'actuator')

    if l_wrist is None or r_wrist is None:
        print("ERROR: Could not find wrist bodies in R1", file=sys.stderr)
        sys.exit(1)


    for child in list(l_wrist):
        ct = _tag(child)
        if ct == 'geom' and child.get('mesh') == 'left_wrist_roll_link':
            l_wrist.remove(child)


    lh_mount = ET.SubElement(l_wrist, 'body', {
        'name': 'left_hand_base',
        'pos': '0.05 0.0 0.0',
        'quat': '0.7071 0.0 0.7071 0.0',
    })


    lh2 = ET.fromstring(lh_path.read_text())
    lh_wb = find_elem(lh2, 'worldbody')
    clone_children(lh_wb, lh_mount)

    for child in lh_mount:
        if _tag(child) == 'body':
            prefix_names(child, 'left_')


    lh_default = find_elem(lh2, 'default')
    r1_default = find_elem(r1, 'default')
    if lh_default is not None and r1_default is not None:
        lh_default.set('class', 'ghand')
        r1_default.append(lh_default)
        lh_mount.set('childclass', 'ghand')


    for child in list(r_wrist):
        ct = _tag(child)
        if ct == 'geom' and child.get('mesh') == 'right_wrist_roll_link':
            r_wrist.remove(child)

    rh_mount = ET.SubElement(r_wrist, 'body', {
        'name': 'right_hand_base', 'childclass': 'ghand',
        'pos': '0.05 0.0 0.0',
        'quat': '0.7071 0.0 -0.7071 0.0',
    })

    lh3 = ET.fromstring(lh_path.read_text())
    lh3_wb = find_elem(lh3, 'worldbody')
    clone_children(lh3_wb, rh_mount)

    for child in rh_mount:
        if _tag(child) == 'body':
            prefix_names(child, 'right_')
    mirror_y_pos(rh_mount)


    left_motors = [
        'left_little_mcp','left_little_pip','left_little_dip',
        'left_ring_mcp','left_ring_pip','left_ring_dip',
        'left_middle_mcp','left_middle_pip','left_middle_dip',
        'left_ff_mcp_aa','left_index_mcp','left_index_pip','left_index_dip',
        'left_thumb_tmc_ps','left_thumb_tmc_aa','left_thumb_tmc_fe',
        'left_thumb_mcp','left_thumb_ip',
    ]
    right_motors = [
        'right_little_mcp','right_little_pip','right_little_dip',
        'right_ring_mcp','right_ring_pip','right_ring_dip',
        'right_middle_mcp','right_middle_pip','right_middle_dip',
        'right_ff_mcp_aa','right_index_mcp','right_index_pip','right_index_dip',
        'right_thumb_tmc_ps','right_thumb_tmc_aa','right_thumb_tmc_fe',
        'right_thumb_mcp','right_thumb_ip',
    ]

    if r1_actuator is not None:
        for jn in left_motors + right_motors:
            ET.SubElement(r1_actuator, 'motor', {
                'name': jn + '_motor',
                'joint': jn,
                'gear': '100',
                'ctrlrange': '-1 1',
            })


    asset = find_elem(r1, 'asset')
    if asset is not None:
        for hand_side, side_dir in [('left', 'left'), ('right', 'right')]:
            hand_mesh_dir = PKG / 'meshes' / 'hand' / side_dir
            for stl_file in sorted(hand_mesh_dir.glob('*.STL')):
                mesh_name = f'{hand_side}_{stl_file.stem}'

                existing = False
                for m in asset.findall('mesh'):
                    if m.get('name') == mesh_name:
                        existing = True
                        break
                if not existing:
                    ET.SubElement(asset, 'mesh', {
                        'name': mesh_name,
                        'content_type': 'model/stl',
                        'file': f'../hand/{side_dir}/{stl_file.name}',
                    })


    for body in r1.iter():
        if _tag(body) != 'body':
            continue
        bn = body.get('name', '')
        for geom in body.findall('geom'):
            mesh = geom.get('mesh')
            if mesh and ('thumb' in mesh or 'index' in mesh or 'middle' in mesh
                         or 'ring' in mesh or 'little' in mesh or 'ff_mcp' in mesh
                         or 'base_link' in mesh):

                if bn.startswith('left_'):
                    prefix = 'left_'
                elif bn.startswith('right_'):
                    prefix = 'right_'
                else:

                    continue

                orig_mesh = mesh
                geom.set('mesh', prefix + orig_mesh)


    indent(r1)
    out_path = PKG / 'mjcf' / 'R1Ghand.xml'
    ET.ElementTree(r1).write(str(out_path), encoding='utf-8', xml_declaration=True)


    n_body = sum(1 for _ in r1.iter() if _tag(_) == 'body')
    n_joint = sum(1 for _ in r1.iter() if _tag(_) == 'joint')
    n_motor = sum(1 for _ in r1.iter() if _tag(_) == 'motor')
    n_mesh = sum(1 for _ in (asset or []) if _tag(_) == 'mesh')
    print(f'[INFO] R1Ghand MJCF written to {out_path}')
    print(f'  Bodies: {n_body}, Joints: {n_joint}, Motors: {n_motor}, Meshes: {n_mesh}')


if __name__ == '__main__':
    main()

