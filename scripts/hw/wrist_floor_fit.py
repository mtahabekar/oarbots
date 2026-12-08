#!/usr/bin/env python3
"""Correct each wrist camera's mount in the robot model from an empty-floor scan (fabric_run.sh wrist-floor-fit).

The obstacle background (`fabric_run.sh obstacle background`) holds one depth capture per camera at the start pose,
with the camera pose the model gave at that moment. The overhead camera's floor is the reference (surveyed, 0.7 deg
and 2 mm in every scan). For each wrist camera this finds the smallest rigid correction, a rotation about the
camera's own origin plus a shift along the floor normal, that puts its floor on the reference floor, and turns it
into a new camera_base origin in oarbot_<robot>.urdf.xacro.

The floor fixes two tilt angles and the height. The turn about the vertical and the sideways position are not
seen by a floor: they stay as the 2026-11-19 printed-tag calibration left them. Used on 2026-12-07 after the
camera angles were set by hand (wrist floors 3.9-4.9 deg, 5-8 cm off the overhead floor).

  wrist_floor_fit.py <background_dir> [--write]
"""
import argparse
import re
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
import obstacle_detect as detector  # noqa: E402

LO, HI = np.array([-.7, -.75, .02]), np.array([.7, .7, 1.3])   # obstacle_detect's default work area
CENTRE = ((LO + HI)/2)[:2]
# Azure Kinect factory camera_base -> depth_camera_link (TF on both robots, 2026-12-07): 1.8 mm up, rpy (-96, 0, -90) deg
BASE_FROM_DEPTH = np.eye(4)
BASE_FROM_DEPTH[:3, :3] = Rotation.from_euler('xyz', [-96., 0., -90.], degrees=True).as_matrix()
BASE_FROM_DEPTH[:3, 3] = [0., 0., .0018]
ORIGIN = re.compile(r'(<xacro:azure_kinect prefix="\$\{prefix\}" parent_link="\$\{prefix\}right_mount">\s*\n'
                    r'\s*<!--[^\n]*-->\s*\n\s*)<origin xyz="([^"]+)" rpy="([^"]+)" />')


def transform(xyz, rpy):
    out = np.eye(4)
    out[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()   # URDF rpy: fixed axes x, y, z
    out[:3, 3] = xyz
    return out


def normal(plane):
    n = np.r_[-plane[:2], 1.]
    return n/np.linalg.norm(n)


def floors(snap, world):
    plane, support = detector.fit_floor(snap, LO, HI, world)
    if plane is None:
        raise SystemExit(f'{snap["frame_id"]}: no floor in the capture ({support} points)')
    return plane


def correction(snap, world, reference):
    """Depth-frame correction D (pose' = pose @ D) that lays this camera's floor on the reference floor."""
    own = floors(snap, world)
    world_from_depth = world[str(snap['root'])] @ snap['T_root_depth']
    axis = np.cross(normal(own), normal(reference))   # the smallest rotation taking this floor normal to the reference
    angle = np.arctan2(np.linalg.norm(axis), normal(own) @ normal(reference))
    rotation = Rotation.from_rotvec(axis/max(np.linalg.norm(axis), 1e-12)*angle)
    pivot = world_from_depth[:3, 3]
    g = np.eye(4)
    g[:3, :3] = rotation.as_matrix()
    g[:3, 3] = pivot - g[:3, :3] @ pivot
    on_own = g[:3, :3] @ np.r_[CENTRE, detector.plane_height(own, CENTRE)] + g[:3, 3]
    n = normal(reference)
    g[:3, 3] += n*(n @ (np.r_[CENTRE, detector.plane_height(reference, CENTRE)] - on_own))
    return own, np.linalg.solve(world_from_depth, g @ world_from_depth)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('background', type=Path)
    ap.add_argument('--write', action='store_true', help='write the new mounts into the robot models')
    a = ap.parse_args()
    world = detector.read_camera_calibration(a.background / 'calibration.yaml')
    with np.load(a.background / 'overhead.npz') as f:
        reference = floors(dict(f), world)
    ok = True
    for robot in ('blue', 'silver'):
        with np.load(a.background / f'{robot}_wrist.npz') as f:
            snap = dict(f)
        if str(snap['frame_id']) != f'oarbot_{robot}/depth_camera_link':
            raise SystemExit(f'{robot}: unexpected frame {snap["frame_id"]}')
        own, d = correction(snap, world, reference)
        before = detector.floor_difference(own, reference, CENTRE)
        replay = dict(snap, T_root_depth=snap['T_root_depth'] @ d)
        after = detector.floor_difference(floors(replay, world), reference, CENTRE)
        turn = np.degrees(Rotation.from_matrix(d[:3, :3]).magnitude())
        print(f'{robot}: floor vs overhead {before[0]:.2f} deg, {before[1]*100:.1f} cm -> after the correction '
              f'{after[0]:.2f} deg, {after[1]*100:.1f} cm (camera turned {turn:.2f} deg, moved '
              f'{np.linalg.norm(d[:3, 3])*100:.1f} cm)')
        passed = after[0] <= 1. and after[1] <= .01
        ok &= passed
        path = REPO / f'src/oarbot_description/urdf/oarbot_{robot}.urdf.xacro'
        text = path.read_text()
        match = ORIGIN.search(text)
        if not match:
            raise SystemExit(f'{path}: wrist camera origin not found')
        mount = transform([float(x) for x in match.group(2).split()], [float(x) for x in match.group(3).split()])
        new = mount @ BASE_FROM_DEPTH @ d @ np.linalg.inv(BASE_FROM_DEPTH)
        xyz = ' '.join(f'{x:.9f}' for x in new[:3, 3])
        rpy = ' '.join(f'{x:.9f}' for x in Rotation.from_matrix(new[:3, :3]).as_euler('xyz'))
        print(f'   mount xyz {match.group(2)} -> {xyz}\n   mount rpy {match.group(3)} -> {rpy}')
        if a.write and passed:
            head = match.group(1).replace(
                match.group(1).strip().splitlines()[-1].strip(),
                f'<!-- Wrist mount: 2026-11-19 printed-tag calibration, tilt and height re-fitted to the floor on '
                f'{a.background.name} (scripts/hw/wrist_floor_fit.py). Before: xyz="{match.group(2)}" '
                f'rpy="{match.group(3)}" -->')
            path.write_text(text[:match.start()] + head + f'<origin xyz="{xyz}" rpy="{rpy}" />' + text[match.end():])
            print(f'   written {path.relative_to(REPO)}')
    if a.write and not ok:
        print('a camera did not pass (<= 1 deg, <= 1 cm after the correction): that model was not changed')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
