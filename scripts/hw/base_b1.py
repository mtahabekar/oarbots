#!/usr/bin/env python3
"""B1 (docs/hardware2_procedure.md block I): does a Dingo's odometry agree with its roof marker?

    python3 scripts/hw/base_b1.py <blue|silver> [--topic odom/filtered] [--seconds 10]   (fabric_run.sh bases-b1)

Read-only on the laptop; the operator drives the base with the teleop (tablet, deadman, base enabled):
  1. roof marker (fabric_run.sh bases, overhead camera) + odometry pose: start
  2. spoken: "drive <robot> about 30 cm and stop"; waits until the odometry moved over 20 cm and then held still 3 s
  3. marker + odometry: out
  4. spoken: "drive it back to its parking spot and stop"; waits for the move back and 3 s still
  5. marker + odometry: back
Per leg, the odometry displacement (rotated into the world by the heading difference at the start) is compared
with the marker displacement: pass within 1 cm and 1 deg (procedure B1). The last marker measurement also says how
far the base ended from calibration.yaml (bases_*.json, as fabric_run.sh bases): re-park if it is not OK.
Unclip the sheet first (one base moving pulls it); Blue's F/T USB runs to Silver's laptop: keep the robots close.
Writes experiments/hardware/sessions/<date>_bases/b1_<robot>_<time>.json.
"""
import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
PASS_M, PASS_DEG = 0.01, 1.0
MOVED_M, STILL_S, STILL_MPS, WAIT_S = 0.20, 3.0, 0.01, 300.0   # still: under 1 cm/s for 3 s


def say(text):
    print(text, flush=True)
    subprocess.run(['spd-say', '-r', '-10', text], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def marker(robot, seconds):
    """The base's roof-marker pose (x, y, yaw_deg) and the bases_*.json written by base_check.py."""
    out_dir = REPO/'experiments/hardware/sessions'/f'{time.strftime("%Y-%m-%d")}_bases'
    before = set(out_dir.glob('bases_*.json')) if out_dir.exists() else set()
    r = subprocess.run([sys.executable, str(REPO/'scripts/hw/base_check.py'), str(seconds)], capture_output=True, text=True)
    print('\n'.join(line for line in r.stdout.splitlines() if 'base:' in line or 'FAIL' in line), flush=True)
    new = sorted(set(out_dir.glob('bases_*.json')) - before)
    if not new:
        sys.exit(f'B1: no marker measurement (base_check exit {r.returncode}): {r.stdout[-300:]} {r.stderr[-300:]}')
    d = json.loads(new[-1].read_text()).get(f'oarbot_{robot}')
    if not d:
        sys.exit(f'B1: {robot} marker not measured ({new[-1].name})')
    m = d['measured']
    return (m['x'], m['y'], m['yaw_deg']), d, new[-1].name


class Odom:
    def __init__(self, robot, topic):
        import rclpy
        from nav_msgs.msg import Odometry
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node(f'base_b1_{robot}')
        self.pose, self.stamps = None, []
        self.node.create_subscription(Odometry, f'/oarbot_{robot}/dingo/platform/{topic}', self.on_odom, 20)

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.degrees(math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z)))
        self.pose = (p.x, p.y, yaw)
        self.stamps = [t for t in self.stamps if time.monotonic() - t < 5.] + [time.monotonic()]

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=.05)

    def rate(self):
        return (len(self.stamps)-1) / (self.stamps[-1]-self.stamps[0]) if len(self.stamps) > 1 else 0.

    def wait_move(self, start, label):
        """Until the pose is over MOVED_M from `start` (or back within 5 cm of it when label == 'back') and still."""
        t0, still_since, last = time.monotonic(), None, self.pose
        while time.monotonic() - t0 < WAIT_S:
            self.spin(.2)
            d = math.hypot(self.pose[0]-start[0], self.pose[1]-start[1])
            arrived = d > MOVED_M if label == 'out' else d < .05
            step = math.hypot(self.pose[0]-last[0], self.pose[1]-last[1])
            last = self.pose
            if arrived and step / .2 < STILL_MPS:
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since >= STILL_S:
                    return True
            else:
                still_since = None
        return False


def compare(m0, m1, o0, o1):
    """Odometry displacement rotated into the world by the heading difference at the start, against the marker's."""
    rot = math.radians(m0[2] - o0[2])
    ox, oy = o1[0]-o0[0], o1[1]-o0[1]
    ow = (ox*math.cos(rot) - oy*math.sin(rot), ox*math.sin(rot) + oy*math.cos(rot))
    mw = (m1[0]-m0[0], m1[1]-m0[1])
    err = math.hypot(ow[0]-mw[0], ow[1]-mw[1])
    dyaw_m = (m1[2]-m0[2]+180) % 360 - 180
    dyaw_o = (o1[2]-o0[2]+180) % 360 - 180
    return dict(marker_m=[round(v, 4) for v in mw], odom_world_m=[round(v, 4) for v in ow],
                marker_dist_m=round(math.hypot(*mw), 4), odom_dist_m=round(math.hypot(*ow), 4),
                error_m=round(err, 4), marker_dyaw_deg=round(dyaw_m, 2), odom_dyaw_deg=round(dyaw_o, 2),
                yaw_error_deg=round(abs(dyaw_m-dyaw_o), 2), passed=err <= PASS_M and abs(dyaw_m-dyaw_o) <= PASS_DEG)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('robot', choices=('blue', 'silver'))
    ap.add_argument('--topic', default='odom/filtered', help='under /oarbot_<robot>/dingo/platform/ (default odom/filtered)')
    ap.add_argument('--seconds', type=float, default=10., help='overhead frames per marker measurement')
    ap.add_argument('--odom-only', action='store_true', help='print the odometry rate and pose, then exit (no marker, no drive)')
    a = ap.parse_args()
    odom = Odom(a.robot, a.topic)
    odom.spin(3.)
    if odom.pose is None:
        sys.exit(f'B1: no odometry on /oarbot_{a.robot}/dingo/platform/{a.topic} in 3 s')
    print(f'odometry /oarbot_{a.robot}/dingo/platform/{a.topic}: {odom.rate():.0f} Hz', flush=True)
    if a.odom_only:
        print(f'pose x {odom.pose[0]:.4f} m, y {odom.pose[1]:.4f} m, yaw {odom.pose[2]:.2f} deg')
        return 0
    report = dict(robot=a.robot, topic=a.topic, odom_hz=odom.rate(), time=time.strftime('%Y-%m-%dT%H:%M:%S'), legs={})
    m0, _, f0 = marker(a.robot, a.seconds); odom.spin(.5); o0 = odom.pose
    report['start'] = dict(marker=m0, odom=o0, bases_json=f0)
    say(f'{a.robot.capitalize()}: drive the base about 30 centimetres with the teleop, then stop and keep still.')
    if not odom.wait_move(o0, 'out'):
        sys.exit('B1: no 20 cm move and stop within 5 min')
    m1, _, f1 = marker(a.robot, a.seconds); odom.spin(.5); o1 = odom.pose
    report['out'] = dict(marker=m1, odom=o1, bases_json=f1)
    report['legs']['out'] = compare(m0, m1, o0, o1)
    say(f'Now drive {a.robot.capitalize()} back to its parking spot, then stop.')
    if not odom.wait_move(o0, 'back'):
        print('B1: did not come back within 5 cm of the start (odometry) in 5 min: measuring where it is', flush=True)
    m2, d2, f2 = marker(a.robot, a.seconds); odom.spin(.5); o2 = odom.pose
    report['back'] = dict(marker=m2, odom=o2, bases_json=f2, vs_calibration=dict(
        (k, d2[k]) for k in ('dx_mm', 'dy_mm', 'dyaw_deg', 'grip_shift_mm', 'level')))
    report['legs']['back'] = compare(m1, m2, o1, o2)
    report['passed'] = all(leg['passed'] for leg in report['legs'].values())
    for name, leg in report['legs'].items():
        print(f'  {"PASS" if leg["passed"] else "FAIL"}  {name}: marker {leg["marker_dist_m"]*100:.1f} cm, odometry '
              f'{leg["odom_dist_m"]*100:.1f} cm, difference {leg["error_m"]*100:.1f} cm (limit {PASS_M*100:.0f}); yaw '
              f'marker {leg["marker_dyaw_deg"]:+.2f} / odometry {leg["odom_dyaw_deg"]:+.2f} deg')
    vc = report['back']['vs_calibration']
    print(f'  parked: {vc["level"]} (grip moved {vc["grip_shift_mm"]} mm from calibration.yaml'
          + ('' if vc['level'] == 'OK' else '; re-park before the next run') + ')')
    out = REPO/'experiments/hardware/sessions'/f'{time.strftime("%Y-%m-%d")}_bases'/f'b1_{a.robot}_{time.strftime("%H%M%S")}.json'
    out.write_text(json.dumps(report, indent=1))
    say(f'B1 {a.robot} {"passed" if report["passed"] else "failed"}.')
    print(f'saved {out.relative_to(REPO)}')
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
