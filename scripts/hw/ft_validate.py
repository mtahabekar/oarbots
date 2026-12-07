#!/usr/bin/env python3
"""Check a wrist F/T calibration (gates H5/H6; docs/fabric_hardware2_prep.md section 1). Runs on the robot's
helper (Kinova action server, TF), started by `fabric_run.sh ft validate <robot> <mode>`:

  rest  --poses CSV     move through held-out wrist poses (Kinova joint action; session in setup_mode, sheet off)
                        and read the COMPENSATED force at rest in each: with a correct calibration it is ~0.
                        Reports |f| per pose, median and max (target: median < 1 N, max < 2 N).
  load  --masses KG...  at the current pose, no motion: hang each known mass from the grip on cue (timed, the
                        operator follows the printed countdown) and compare the change of compensated force,
                        rotated into base_link, with m g straight down: scale (1 = right), direction error (deg),
                        and the sign (gravity must read as a force toward -z of base_link on the tool when
                        force_on_robot_sign is +1). Target: scale within 5 %, direction within 5 deg.
  drift --minutes N     at rest: 1 s means of the compensated force for N minutes; slope (N/min) and range.
                        Target: under 0.2 N/min, range under 1 N over 10 min (decides how often to re-tare).
  record --seconds N    no motion: the compensated force (base_link) for N seconds while a person loads the grip by hand
                        (capacity tests, test guide section 3.4: grip slip = the peak before the corner slides; arm margin =
                        the largest pull the arm holds). Reports peak |f|, its time, p95, and a 10 Hz trace of |f|.
  motion --poses CSV    no sheet: the arm moves three times between the first two poses (Kinova joint action at
                        the driver's speed); the compensated force while moving is the error the runs would see
                        from tool inertia, cable drag and the compensation's TF timing (H6). Reports p95 |f| per leg.

The last line printed is `RESULT <json>`; fabric_run.sh saves it under experiments/hardware/sessions/<date>_ft/.
"""
import argparse
import csv
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


class Checker:
    def __init__(self, robot):
        rclpy.init()
        self.node = rclpy.create_node('ft_validate', namespace=f'oarbot_{robot}')
        self.prefix = f'oarbot_{robot}/'
        self.samples = []   # (t, force in base_link)
        self.sensor = []    # force in the measurement frame (what a tare in the F/T node would subtract)
        self.tf = Buffer(); self.listener = TransformListener(self.tf, self.node)
        self.node.create_subscription(WrenchStamped, 'force_torque_calibrated', self.wrench, qos_profile_sensor_data)
        self.action = None

    def wrench(self, msg):
        try:
            t = self.tf.lookup_transform(self.prefix+'base_link', msg.header.frame_id, Time())
        except Exception:
            return
        f = msg.wrench.force
        self.samples.append((time.monotonic(), quat_matrix(t.transform.rotation) @ np.array([f.x, f.y, f.z])))
        self.sensor.append(np.array([f.x, f.y, f.z]))

    def spin(self, seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.05)

    def mean(self, seconds):
        self.samples.clear(); self.sensor.clear(); self.spin(seconds)
        if len(self.samples) < 10:
            raise RuntimeError('no compensated force (is the F/T node running with its calibration?)')
        return np.mean([f for _, f in self.samples], axis=0), len(self.samples)/seconds

    def move(self, q_rad, speed_note=''):
        from kinova_msgs.action import ArmJointAngles
        from kinova_msgs.msg import JointAngles
        if self.action is None:
            self.action = ActionClient(self.node, ArmJointAngles, 'kinova/j2n6s300_driver/joint_angles')
            if not self.action.wait_for_server(timeout_sec=5.):
                raise RuntimeError('Kinova joint-angle action not available (start the session with setup_mode:=true)')
        goal = ArmJointAngles.Goal()
        goal.angles = JointAngles(**{f'joint{i+1}': math.degrees(v) for i, v in enumerate(q_rad)})
        future = self.action.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.)
        handle = future.result()
        if not handle or not handle.accepted:
            raise RuntimeError('joint move rejected')
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, result, timeout_sec=60.)


def cue(text, seconds):
    for left in range(int(seconds), 0, -1):
        print(f'  {text}: {left:2d} s', flush=True)
        time.sleep(1)


def read_poses(path):
    with open(path) as f:
        return [[float(v) for v in row] for row in csv.reader(f) if row]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('robot', choices=['blue', 'silver'])
    ap.add_argument('mode', choices=['rest', 'load', 'drift', 'motion', 'record'])
    ap.add_argument('--seconds', type=float, default=20.)
    ap.add_argument('--label', default='')
    ap.add_argument('--poses')
    ap.add_argument('--masses', nargs='*', type=float, default=[.2, .5, 1.])
    ap.add_argument('--minutes', type=float, default=10.)
    ap.add_argument('--tare', action='store_true',
                    help='rest: zero at the current pose first (the start pose) and report each pose against it, in the sensor '
                         'frame (as a tare in the F/T node would) and in base_link; with --poses near the start pose')
    a = ap.parse_args()
    c = Checker(a.robot)
    c.spin(2.)
    result = dict(robot=a.robot, mode=a.mode, time=time.strftime('%F %T'))
    if a.mode == 'rest':
        rows = []
        if a.tare:
            tare_base, _ = c.mean(3.)
            tare_sensor = np.mean(c.sensor, axis=0)
            result.update(tare_base_n=tare_base.round(3).tolist(), tare_sensor_n=tare_sensor.round(3).tolist())
            print(f'tare at the current pose: |f| {np.linalg.norm(tare_base):.2f} N', flush=True)
        for k, q in enumerate(read_poses(a.poses)):
            print(f'pose {k+1}: moving', flush=True)
            c.move(q); c.spin(5.)
            f, rate = c.mean(2.)
            row = dict(pose=k+1, force_base_n=f.round(3).tolist(), norm_n=float(np.linalg.norm(f)), rate_hz=rate)
            if a.tare:
                fs = np.mean(c.sensor, axis=0)
                row.update(untared_norm_n=row['norm_n'], tared_base_norm_n=float(np.linalg.norm(f - tare_base)),
                           norm_n=float(np.linalg.norm(fs - tare_sensor)))   # judged: the sensor-frame tare (as in the node)
            rows.append(row)
            print(f'  |f| {rows[-1]["norm_n"]:.2f} N  ({rate:.0f} Hz)', flush=True)
        norms = [r['norm_n'] for r in rows]
        result.update(poses=rows, median_n=float(np.median(norms)), max_n=float(np.max(norms)),
                      passed=bool(np.median(norms) < 1. and np.max(norms) < 2.))
    elif a.mode == 'load':
        g = np.array([0., 0., -9.81])
        rows = []
        for m in a.masses:
            print(f'mass {m} kg: keep the grip free and still', flush=True)
            base, _ = c.mean(3.)
            cue(f'hang {m} kg from the grip now, then hands off', 15)
            cue('settling', 5)
            loaded, _ = c.mean(3.)
            d = loaded-base
            expected = m*g
            scale = float(np.linalg.norm(d)/np.linalg.norm(expected))
            angle = float(np.degrees(np.arccos(np.clip(d @ expected/np.linalg.norm(d)/np.linalg.norm(expected), -1, 1))))
            rows.append(dict(mass_kg=m, change_base_n=d.round(3).tolist(), scale=scale, direction_error_deg=angle))
            print(f'  scale {scale:.3f}, direction error {angle:.1f} deg', flush=True)
            cue('remove the mass', 10)
        result.update(loads=rows, passed=bool(all(abs(r['scale']-1) < .05 and r['direction_error_deg'] < 5 for r in rows)))
    elif a.mode == 'drift':
        means, start = [], time.monotonic()
        while time.monotonic()-start < a.minutes*60:
            f, _ = c.mean(1.)
            means.append((time.monotonic()-start, *f))
        t, f = np.array(means)[:, 0]/60, np.array(means)[:, 1:]
        slope = [float(np.polyfit(t, f[:, i], 1)[0]) for i in range(3)]
        result.update(minutes=float(t[-1]), slope_n_per_min=slope, range_n=(f.max(0)-f.min(0)).round(3).tolist(),
                      passed=bool(np.linalg.norm(slope) < .2 and np.max(f.max(0)-f.min(0)) < 1.))
    elif a.mode == 'record':
        base, _ = c.mean(2.)
        print(f'recording {a.seconds:g} s ({a.label or "unlabelled"}): load the grip now', flush=True)
        c.samples.clear(); c.spin(a.seconds)
        t = np.array([s_[0] for s_ in c.samples]); f = np.array([s_[1] for s_ in c.samples])-base
        if len(t) < 10:
            raise RuntimeError('no compensated force while recording')
        norm = np.linalg.norm(f, axis=1); k = int(np.argmax(norm))
        grid = np.arange(t[0], t[-1], .1)
        result.update(label=a.label, seconds=a.seconds, peak_n=float(norm[k]), peak_at_s=float(t[k]-t[0]),
                      peak_vector_base_n=f[k].round(2).tolist(), p95_n=float(np.percentile(norm, 95)),
                      trace_10hz_n=np.interp(grid, t, norm).round(2).tolist())
        print(f'  peak {norm[k]:.2f} N at {t[k]-t[0]:.1f} s, p95 {np.percentile(norm, 95):.2f} N', flush=True)
    else:
        qs = read_poses(a.poses)[:2]
        rows = []
        for k in range(3):
            for q in qs:
                c.samples.clear()
                c.move(q)
                norms = [np.linalg.norm(f) for _, f in c.samples]
                rows.append(dict(leg=len(rows)+1, p95_n=float(np.percentile(norms, 95)) if norms else None))
                print(f'  leg {len(rows)}: p95 |f| while moving {rows[-1]["p95_n"]}', flush=True)
        result.update(legs=rows, note='Kinova action speed (the driver default); compare with the runs at 36 deg/s')
    print('RESULT ' + json.dumps(result), flush=True)


if __name__ == '__main__':
    main()
