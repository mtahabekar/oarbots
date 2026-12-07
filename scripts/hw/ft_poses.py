#!/usr/bin/env python3
"""Wrist F/T calibration poses around the experiment's grasp pose (H5, docs/fabric_hardware2_prep.md section 1).

    python3 scripts/hw/ft_poses.py <blue|silver> [--out experiments/hardware/cell/ft_poses_<robot>.csv]

The gravity calibration (force_torque_calibration: tool mass, centre of mass, force and torque bias, 10
unknowns) needs gravity to point in well-spread directions in the sensor frame. Moving the whole arm risks the
other robot, the sheet's frame and the cables; moving only the wrist (joints 4-6) about the grasp pose keeps
the arm where it works during the runs, with the tool, camera and cables routed as in the runs. The script
chooses the wrist offsets, then checks with the robot's own URDF (xacro of oarbot_description, the chain
base_link -> j2n6s300_ft_measurement, as the calibration node's TF) that:
  - the calibration's design matrix is well conditioned (the node refuses > 1e6; this asks < 1e3), and
  - gravity in the sensor frame spans at least 60 deg from its mean in some pose (spread).
Writes the CSV (radians, one pose per row, in the driver's convention) the node reads, plus a held-out
validation set (_validate.csv: different wrist offsets) for `fabric_run.sh ft validate`.
Joint 6 is limited to +/-90 deg from the grasp (the wrist camera's cable; sweep of 2026-11-19 reached 118 deg).
"""
import argparse
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'src/oarbot_runtime'))
sys.path.insert(0, str(REPO / 'src/force_torque_calibration'))
from oarbot_runtime.arm_kinematics import Chain  # noqa: E402
from force_torque_calibration.calibration_math import design_matrix  # noqa: E402

CAL_OFFSETS = dict(j4=(-.6, 0., .6), j5=(-.6, 0., .6), j6=(-np.pi/2, 0., np.pi/2))
VAL_OFFSETS = dict(j4=(-.3, .3), j5=(-.3, .3), j6=(-np.pi/4, np.pi/4))


def urdf(robot):
    xacro = REPO / f'src/oarbot_description/urdf/oarbot_{robot}.urdf.xacro'
    out = subprocess.run(['ros2', 'run', 'xacro', 'xacro', str(xacro)], capture_output=True, text=True, check=True)
    return out.stdout


def poses(grasp, offsets):
    """Wrist offsets about the grasp, in serpentine order: joint 6 sweeps back and forth instead of jumping 180 deg
    every third pose (the wrist camera's cable), and joint 5 likewise within each joint-4 value."""
    out, j5_up, j6_up = [], True, True
    for a in offsets['j4']:
        for b in (offsets['j5'] if j5_up else offsets['j5'][::-1]):
            for c in (offsets['j6'] if j6_up else offsets['j6'][::-1]):
                out.append(np.array(grasp) + [0., 0., 0., a, b, c])
            j6_up = not j6_up
        j5_up = not j5_up
    return out


def gravity_in_sensor(chain, q):
    R = chain.fk(q)[:3, :3]                   # sensor frame in base_link
    return R.T @ np.array([0., 0., -9.81])


def check(chain, qs, label):
    g = np.array([gravity_in_sensor(chain, q) for q in qs])
    A = np.vstack([design_matrix(v) for v in g])
    s = np.linalg.svd(A, compute_uv=False)
    unit = g / np.linalg.norm(g, axis=1, keepdims=True)
    mean = unit.mean(axis=0); mean /= np.linalg.norm(mean)
    spread = float(np.degrees(np.arccos(np.clip(unit @ mean, -1, 1))).max())
    print(f'{label}: {len(qs)} poses, design condition {s[0]/s[-1]:.0f}, gravity spread up to {spread:.0f} deg from its mean')
    return s[0] / s[-1], spread


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('robot', choices=['blue', 'silver'])
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    grasp = yaml.safe_load((REPO / 'experiments/hardware/cell/grasp.yaml').read_text())[a.robot]
    chain = Chain(urdf(a.robot), f'oarbot_{a.robot}/base_link', f'oarbot_{a.robot}/j2n6s300_ft_measurement')
    cal, val = poses(grasp, CAL_OFFSETS), poses(grasp, VAL_OFFSETS)
    cond, spread = check(chain, cal, 'calibration')
    check(chain, val, 'validation (held out)')
    if cond > 1e3 or spread < 60:
        sys.exit('pose set does not excite the calibration well enough; widen CAL_OFFSETS')
    out = Path(a.out or REPO / f'experiments/hardware/cell/ft_poses_{a.robot}.csv')
    np.savetxt(out, np.array(cal), delimiter=',', fmt='%.6f')
    np.savetxt(out.with_name(out.stem + '_validate.csv'), np.array(val), delimiter=',', fmt='%.6f')
    print(f'wrote {out} and {out.with_name(out.stem + "_validate.csv")}')


if __name__ == '__main__':
    main()
