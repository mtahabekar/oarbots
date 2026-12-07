#!/usr/bin/env python3
"""Solve the experiment's start pose in Kinova Home's arm configuration, for the bases where calibration.yaml has them.

    python3 scripts/hw/start_pose_solve.py                 # report only
    python3 scripts/hw/start_pose_solve.py --write         # grasp.yaml and warmup_grasp.yaml (same pose)

Since 2026-12-07 (hardware session 2, user) the arms start from Home instead of the November grasp pose, which
was 217 deg of joint motion away (elbow and wrist flipped). Study: experiments/hardware/sessions/2026-12-07_layout.
Each grip is placed in the world:
  - robot span --span (default 0.77 m, 3.5 cm inside the stretch guard's 80.5 cm) along the line between the
    two bases, centred between them;
  - --forward (default 0.474 m) ahead of the bases' mean position along their mean heading, and --height
    (default 1.03 m) above the floor;
  - tool orientation: Home's, pitched --pitch (default 20 deg) down about the horizontal axis normal to the tool
    (the wrist camera looks down at the sheet).
Joints by damped least squares from Home (the same arm configuration: no joint more than ~35 deg from Home).
Reported per robot: the largest joint move from Home, the smallest singular value, and the grip's reach in 10
directions with the bridge's control law (position moves, orientation held), stopping at a joint limit
(joints 2, 3) or a singular pose (sigma < 0.02).
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

REPO = Path(__file__).resolve().parents[2]
CELL = REPO / 'experiments' / 'hardware' / 'cell'
sys.path.insert(0, str(REPO / 'src' / 'oarbot_runtime'))
from oarbot_runtime.arm_kinematics import Chain  # noqa: E402

URDF = REPO / 'experiments' / 'hardware' / 'sessions' / '2026-11-20_warmup_pose' / '{robot}.urdf'
HOME = {'blue': [-1.4774338884599887, 2.9247900355686225, 0.9923351677394475, -2.074164931804627, 1.4422766999615257,
                 1.323276941918806],
        'silver': [1.4920, 3.3590, 5.2840, 2.0720, -1.4430, -1.3020]}
LIM = {1: (0.8203, 5.4629), 2: (0.3316, 5.9516)}
GUARD_SPAN_M = 0.805


def T(t):
    M = np.eye(4)
    M[:3, :3] = R.from_quat(t['rotation_xyzw']).as_matrix()
    M[:3, 3] = t['translation']
    return M


def srdf_home(robot):
    import re
    text = (REPO / 'src' / f'oarbot_{robot}_moveit' / 'config' / f'oarbot_{robot}.srdf').read_text()
    block = re.search(r'<group_state name="Home" group="arm">(.*?)</group_state>', text, re.S).group(1)
    vals = dict(re.findall(r'joint name="[^"]*joint_(\d)" value="([^"]+)"', block))
    return [float(vals[str(i)]) for i in range(1, 7)]


class Arm:
    def __init__(self, robot, cal):
        tf = {t['child']: t for t in cal['transforms']}
        self.c = Chain(URDF.read_text().replace('{robot}', robot) if False else Path(str(URDF).format(robot=robot)).read_text(),
                       f'oarbot_{robot}/base_link', f'oarbot_{robot}/j2n6s300_end_effector')
        self.Eg = T(tf[f'oarbot_{robot}/fabric_grip'])
        self.Wb = T(tf[f'oarbot_{robot}/base_link'])

    def fk(self, q):
        return self.Wb @ self.c.fk(np.asarray(q, float), self.Eg)

    def ik(self, q, goal_w, iters=300):
        Rb = self.Wb[:3, :3]
        for _ in range(iters):
            J, Tc = self.c.jacobian(q, self.Eg)
            Tw = self.Wb @ Tc
            e = np.r_[Rb.T @ (goal_w[:3, 3] - Tw[:3, 3]), Rb.T @ R.from_matrix(goal_w[:3, :3] @ Tw[:3, :3].T).as_rotvec()]
            if np.linalg.norm(e[:3]) < 1e-5 and np.linalg.norm(e[3:]) < 1e-4:
                return q, True
            q = q + J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
        return q, False

    def ok(self, q):
        return all(lo <= q[i] <= hi for i, (lo, hi) in LIM.items()) and self.sigma(q) >= 0.02

    def sigma(self, q):
        return float(np.linalg.svd(self.c.jacobian(np.asarray(q, float), self.Eg)[0], compute_uv=False)[-1])

    def reach(self, q0, d_world, maxr=0.40, step=0.01):
        T0 = self.fk(q0)
        q = np.array(q0, float)
        for k in range(1, int(maxr / step) + 1):
            g = T0.copy()
            g[:3, 3] += np.asarray(d_world) * step * k
            q, conv = self.ik(q, g, 40)
            if not conv or not self.ok(q):
                return step * (k - 1)
        return maxr


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--span', type=float, default=0.77)
    ap.add_argument('--forward', type=float, default=0.474)
    ap.add_argument('--height', type=float, default=1.03)
    ap.add_argument('--pitch', type=float, default=20.0)
    ap.add_argument('--write', action='store_true')
    a = ap.parse_args()
    if a.span > GUARD_SPAN_M - 0.02:
        sys.exit(f'span {a.span} m too close to the stretch guard limit {GUARD_SPAN_M} m')
    cal = yaml.safe_load((CELL / 'calibration.yaml').read_text())
    arms = {r: Arm(r, cal) for r in ('blue', 'silver')}
    base = {r: arms[r].Wb[:3, 3] for r in arms}
    heading = {r: arms[r].Wb[:3, 0] for r in arms}
    fwd = (heading['blue'] + heading['silver'])[:2]
    fwd /= np.linalg.norm(fwd)
    across = (base['silver'] - base['blue'])[:2]
    across /= np.linalg.norm(across)                    # Blue -> Silver
    mid = (base['blue'] + base['silver'])[:2] / 2 + a.forward * fwd
    grip = {'blue': mid - a.span / 2 * across, 'silver': mid + a.span / 2 * across}
    out, report = {}, {}
    for r, arm in arms.items():
        H = np.array(srdf_home(r) if r == 'blue' else HOME[r], float)
        Th = arm.fk(H)
        goal = Th.copy()
        goal[:3, 3] = [*grip[r], a.height]
        z = Th[:3, 2]
        ax = np.cross(z, [0, 0, 1])
        ax /= np.linalg.norm(ax)
        goal[:3, :3] = R.from_rotvec(-ax * math.radians(a.pitch)).as_matrix() @ Th[:3, :3]
        q, conv = arm.ik(H.copy(), goal)
        if not conv or not arm.ok(q):
            sys.exit(f'{r}: no start pose in Home\'s configuration for grip {np.round(goal[:3, 3], 3)} '
                     f'(converged {conv}, sigma {arm.sigma(q):.3f}); bases too close or too far?')
        move = float(np.degrees(np.max(np.abs(q - H))))
        inward = across if r == 'blue' else -across
        dirs = {'toward person': [*fwd, 0], 'back': [*-fwd, 0], 'inward': [*inward, 0], 'outward': [*-inward, 0],
                'up': [0, 0, 1], 'down': [0, 0, -1]}
        for k1, k2 in (('toward person', 'inward'), ('toward person', 'outward'), ('back', 'inward'), ('back', 'outward')):
            v = np.array(dirs[k1]) + np.array(dirs[k2])
            dirs[f'{k1}+{k2}'] = (v / np.linalg.norm(v)).tolist()
        reach = {k: round(100 * arm.reach(q, np.array(v, float))) for k, v in dirs.items()}
        out[r] = [float(v) for v in q]
        report[r] = {'joints': out[r], 'grip_world': np.round(arm.fk(q)[:3, 3], 4).tolist(), 'max_joint_move_from_home_deg': round(move, 1),
                     'sigma_min': round(arm.sigma(q), 3), 'reach_cm': reach}
        print(f'{r:6s} grip {report[r]["grip_world"]}  joints from Home <= {move:.0f} deg  sigma {arm.sigma(q):.3f}')
        print(f'       reach cm: {reach}')
    span = float(np.linalg.norm(np.array(report['blue']['grip_world']) - np.array(report['silver']['grip_world'])))
    print(f'robot span {span*100:.1f} cm (guard limit {GUARD_SPAN_M*100:.1f} cm)')
    if not a.write:
        return
    stamp = time.strftime('%Y-%m-%d %H:%M')
    src = (f'near-Home start pose (scripts/hw/start_pose_solve.py, {stamp}): span {a.span} m, forward {a.forward} m, '
           f'height {a.height} m, tool pitched {a.pitch} deg down from Home')
    head = ('# Grasp (start) pose per robot: arm joint angles in rad, in the driver\'s and the URDF\'s convention (as\n'
            '# /oarbot_<robot>/joint_states reports them). Since 2026-12-07 (hardware session 2, user): in Kinova Home\'s arm\n'
            '# configuration, a short joint move from Home, with the bases further apart (base_layouts.yaml hw2).\n'
            '# Written by scripts/hw/start_pose_solve.py for the bases in calibration.yaml; report in\n'
            '# experiments/hardware/sessions/2026-12-07_layout/start_pose.json. The November pose (217 deg from Home,\n'
            '# elbow and wrist flipped) is kept in grasp_november.yaml.\n')
    doc = {'source': src, 'robot_span_m': round(span, 4), 'blue': out['blue'], 'silver': out['silver']}
    if not (CELL / 'grasp_november.yaml').exists():
        (CELL / 'grasp_november.yaml').write_text((CELL / 'grasp.yaml').read_text())
    (CELL / 'grasp.yaml').write_text(head + yaml.safe_dump(doc, sort_keys=False, default_flow_style=None))
    warm = dict(yaml.safe_load((CELL / 'warmup_grasp.yaml').read_text()))
    warm.update({'source': 'Warm-up pose = the start pose (grasp.yaml), ' + src, 'robot_span_m': span,
                 'reserve_m': GUARD_SPAN_M - span, 'blue': out['blue'], 'silver': out['silver']})
    warm.pop('validation_report', None)
    (CELL / 'warmup_grasp.yaml').write_text(yaml.safe_dump(warm, sort_keys=False))
    rep = REPO / 'experiments' / 'hardware' / 'sessions' / '2026-12-07_layout' / 'start_pose.json'
    rep.write_text(json.dumps({'args': vars(a), 'span_m': span, **report}, indent=1))
    print(f'written: grasp.yaml, warmup_grasp.yaml, {rep.relative_to(REPO)}')


if __name__ == '__main__':
    main()
