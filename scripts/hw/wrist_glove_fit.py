#!/usr/bin/env python3
"""Correct each wrist camera's turn about the vertical and its sideways position from the glove tags
(fabric_run.sh wrist-glove-fit [seconds] [--write]).

Complements wrist_floor_fit.py, which sets the tilt and the height from the floor (a floor cannot show the other
three). The person moves both gloves slowly around the area under the sheet, tags toward the cameras, for
`seconds` (default 75; spoken start and end). Every glove tag a wrist camera reports within 40 ms of the overhead
camera reporting the same hand is a pair: the same point seen by both, each put into the world with the model's
camera pose at its capture time. The overhead camera is the reference (surveyed). Per wrist camera, a rotation
about the vertical through the camera and a horizontal shift that best map its points onto the overhead's
(least squares after dropping pairs > 2.5 x the median error), written as a new camera_base origin in
oarbot_<robot>.urdf.xacro with --write (only if it at least halves the horizontal error and that ends <= 2 cm).
Tilt and height are not touched. Then: commit, push, deploy-helpers, and check with a new obstacle background.

Written 2026-12-07 after the wrist cameras were turned by hand (tilt and sideways).
"""
import argparse
import json
import re
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import rclpy.node
from fabric_state_msgs.msg import GloveObservations
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformException, TransformListener

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import obstacle_detect  # noqa: E402  (the cell's world -> camera/robot roots; the world frame is only on TF while a twin runs)
ROOTS = {'overhead': 'nuc/camera_base', 'blue': 'oarbot_blue/base_link', 'silver': 'oarbot_silver/base_link'}
TOPICS = {'overhead': '/nuc/fabric/gloves', 'blue': '/oarbot_blue/azure_kinect/fabric/gloves',
          'silver': '/oarbot_silver/azure_kinect/fabric/gloves'}
MAX_SKEW_S = .04
ORIGIN = re.compile(r'(<xacro:azure_kinect prefix="\$\{prefix\}" parent_link="\$\{prefix\}right_mount">\s*\n'
                    r'\s*<!--[^\n]*-->\s*\n\s*)<origin xyz="([^"]+)" rpy="([^"]+)" />')


def say(text):
    print(f'{time.strftime("%H:%M:%S")} SAY: {text}', flush=True)
    subprocess.Popen(['spd-say', '-r', '-10', text], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def matrix(t):
    out = np.eye(4)
    q = t.transform.rotation
    out[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    v = t.transform.translation
    out[:3, 3] = [v.x, v.y, v.z]
    return out


def transform(xyz, rpy):
    out = np.eye(4)
    out[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    out[:3, 3] = xyz
    return out


class Collector(rclpy.node.Node):
    def __init__(self):
        super().__init__('wrist_glove_fit')
        self.world = obstacle_detect.read_camera_calibration(REPO / 'experiments/hardware/cell/calibration.yaml')
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.seen = {k: [] for k in TOPICS}        # camera -> [(stamp s, hand, world xyz)]; paired at the end
        self.misses = 0
        for camera, topic in TOPICS.items():
            self.create_subscription(GloveObservations, topic, lambda m, c=camera: self.on_gloves(c, m),
                                     qos_profile_sensor_data)

    def on_gloves(self, camera, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        try:
            world = self.world[ROOTS[camera]] @ matrix(
                self.tf.lookup_transform(ROOTS[camera], msg.header.frame_id, Time.from_msg(msg.header.stamp)))
        except TransformException:
            self.misses += 1
            return
        self.seen[camera] += [(stamp, h.hand_id, world[:3, :3] @ [h.position.x, h.position.y, h.position.z] + world[:3, 3])
                              for h in msg.hands]

    def static(self, camera):
        """World pose of a camera's RGB frame now (the arms stand still; for --logs)."""
        frame = {'overhead': 'nuc/rgb_camera_link'}.get(camera, f'oarbot_{camera}/rgb_camera_link')
        return self.world[ROOTS[camera]] @ matrix(self.tf.lookup_transform(ROOTS[camera], frame, Time()))

    def pairs(self, still_m=.01):
        """Per wrist camera: (wrist world xyz, overhead world xyz) for the same hand within MAX_SKEW_S, matched after
        collection (2026-12-07: matching on arrival lost every Blue sighting, which arrives ~40 ms before the
        overhead's), and only while the overhead sees that hand still (within still_m over +-0.3 s)."""
        out = {}
        for camera in ('blue', 'silver'):
            rows = []
            for hand in ('human_left', 'human_right'):
                ov = sorted((t, p) for t, h, p in self.seen['overhead'] if h == hand)
                if not ov:
                    continue
                times, points = np.array([t for t, _ in ov]), np.array([p for _, p in ov])
                for t, h, p in self.seen[camera]:
                    if h != hand:
                        continue
                    i = int(np.argmin(abs(times - t)))
                    if abs(times[i] - t) > MAX_SKEW_S:
                        continue
                    near = points[abs(times - t) <= .3]
                    if np.linalg.norm(near.max(0) - near.min(0)) <= still_m:
                        rows.append((p, points[i]))
            out[camera] = rows
        return out

    def camera_base(self, robot):
        return self.world[ROOTS[robot]] @ matrix(self.tf.lookup_transform(ROOTS[robot], f'oarbot_{robot}/camera_base', Time()))


def fit(wrist, overhead, pivot):
    """Rotation about the vertical through `pivot` and a horizontal shift: wrist xy -> overhead xy (2-D Procrustes)."""
    keep = np.ones(len(wrist), bool)
    for _ in range(3):
        a, b = wrist[keep, :2] - pivot[:2], overhead[keep, :2]
        ma, mb = a.mean(0), b.mean(0)
        h = (a - ma).T @ (b - mb)
        angle = np.arctan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
        r = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
        shift = mb - r @ ma
        error = np.linalg.norm((wrist[:, :2] - pivot[:2]) @ r.T + shift - overhead[:, :2], axis=1)
        keep = error <= 2.5*np.median(error)
    g = np.eye(4)
    g[:2, :2] = r
    g[:2, 3] = shift - r @ pivot[:2]   # x' = r (x - pivot) + shift
    return g, np.degrees(angle), error, keep


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('seconds', type=float, nargs='?', default=75.)
    ap.add_argument('--write', action='store_true')
    ap.add_argument('--placements', type=int, default=0, metavar='N',
                    help='still gloves: N spoken placements (move 8 s, ignored; hold 6 s, measured) instead of free motion')
    ap.add_argument('--out', type=Path, default=REPO / f'experiments/hardware/sessions/{time.strftime("%F")}_wrist_glove_fit')
    ap.add_argument('--logs', type=Path, metavar='DIR',
                    help='fit from saved perception glove logs (DIR/overhead.jsonl, blue.jsonl, silver.jsonl) instead of live')
    ap.add_argument('--window', type=float, nargs=2, default=(0., 1e12), metavar=('START', 'STOP'),
                    help='with --logs: only sightings stamped in this window (unix s)')
    ap.add_argument('--apply', type=Path, metavar='RESULT_JSON',
                    help='write the accepted mounts of a saved result into the robot models (no collection)')
    a = ap.parse_args()
    if a.apply:
        for robot, row in json.loads(a.apply.read_text()).items():
            path = REPO / f'src/oarbot_description/urdf/oarbot_{robot}.urdf.xacro'
            text = path.read_text()
            match = ORIGIN.search(text)
            if not row['accepted'] or [match.group(2), match.group(3)] != row['mount_before']:
                print(f'{robot}: not applied (not accepted, or the model changed since that run)')
                continue
            xyz, rpy = row['mount_after']
            head = match.group(1).replace(
                match.group(1).strip().splitlines()[-1].strip(),
                f'<!-- Wrist mount: tilt/height from the floor (wrist_floor_fit.py), turn about the vertical and sideways '
                f'from the glove tags, {a.apply.name} (wrist_glove_fit.py). Before: xyz="{match.group(2)}" '
                f'rpy="{match.group(3)}" -->')
            path.write_text(text[:match.start()] + head + f'<origin xyz="{xyz}" rpy="{rpy}" />' + text[match.end():])
            print(f'{robot}: written {path.relative_to(REPO)}')
        return 0
    rclpy.init()
    node = Collector()
    def spin(seconds, keep=True):
        counts = {c: len(v) for c, v in node.seen.items()}
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        if not keep:   # sightings taken while the gloves were being moved are dropped
            for c in node.seen:
                del node.seen[c][counts[c]:]

    still = .01
    if a.logs:   # the perception runs' own glove logs (camera frame), with today's camera poses (arms still)
        spin(2)
        start, stop = a.window
        for camera in TOPICS:
            pose = node.static(camera)
            for line in (a.logs / f'{camera}.jsonl').read_text().splitlines():
                row = json.loads(line)
                if start <= row['stamp'] <= stop:
                    node.seen[camera] += [(row['stamp'], h['hand'], pose[:3, :3] @ h['camera_m'] + pose[:3, 3])
                                          for h in row['hands']]
        print('sightings ' + ', '.join(f'{c} {len(v)}' for c, v in node.seen.items()))
    elif a.placements:
        say('Wrist camera check with still gloves. Lay both gloves flat, tags up, on the box or a stool under the '
            'sheet area, where the overhead and a wrist camera see them. I will say move and hold.')
        spin(10, keep=False)
        for k in range(a.placements):
            say(f'Spot {k + 1} of {a.placements}: move both gloves to a new place. Spread them: left and right, '
                'near and far, high and low.' if k == 0 else f'Spot {k + 1}: move.')
            spin(8, keep=False)
            say('Hold. Step back.')
            before = {r: len(p) for r, p in node.pairs().items()}
            spin(6)
            log = ', '.join(f'{r} {len(p) - before[r]}' for r, p in node.pairs().items())
            print(f'{time.strftime("%H:%M:%S")} spot {k + 1}: pairs {log}', flush=True)
        say('Done.')
    else:
        say('Wrist camera check. Take both gloves, tags toward the cameras, under the robots. In ten seconds, move them '
            'slowly around the whole area under the sheet: left and right, near and far, high and low. Keep moving slowly.')
        spin(10, keep=False)
        say('Start moving now.')
        spin(a.seconds/2)
        pairs = node.pairs(still_m=1e9)
        say(f'Halfway. Pairs: blue {len(pairs["blue"])}, silver {len(pairs["silver"])}. Keep moving slowly.')
        spin(a.seconds/2)
        say('Done. You can stop.')
    bases = {robot: node.camera_base(robot) for robot in ('blue', 'silver')}
    a.out.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime('%H%M%S')
    report, ok = {}, True
    for robot, pairs in node.pairs(still).items():
        if len(pairs) < 60:
            print(f'{robot}: only {len(pairs)} pairs: not fitted (need 60; were both gloves in view of this wrist camera?)')
            ok = False
            continue
        wrist, overhead = (np.array(x) for x in zip(*pairs))
        spread = np.ptp(overhead, axis=0)
        world_base = bases[robot]
        g, angle, error, keep = fit(wrist, overhead, world_base[:3, 3])
        before = np.linalg.norm(wrist[:, :2] - overhead[:, :2], axis=1)
        dz = wrist[:, 2] - overhead[:, 2]
        good = np.median(error[keep]) <= .02 and np.median(error[keep]) <= .5*np.median(before) and min(spread[:2]) >= .2
        print(f'{robot}: {len(pairs)} pairs ({keep.sum()} kept), spread x {spread[0]:.2f} y {spread[1]:.2f} z {spread[2]:.2f} m; '
              f'horizontal error median {np.median(before)*100:.1f} -> {np.median(error[keep])*100:.1f} cm; '
              f'turn {angle:+.2f} deg, shift {np.linalg.norm(g[:2, 3] + g[:2, :2] @ world_base[:2, 3] - world_base[:2, 3])*100:.1f} cm; '
              f'height difference median {np.median(dz)*100:+.1f} cm (not corrected here)')
        path = REPO / f'src/oarbot_description/urdf/oarbot_{robot}.urdf.xacro'
        text = path.read_text()
        match = ORIGIN.search(text)
        mount = transform([float(x) for x in match.group(2).split()], [float(x) for x in match.group(3).split()])
        new = mount @ np.linalg.solve(world_base, g @ world_base)
        xyz = ' '.join(f'{x:.9f}' for x in new[:3, 3])
        rpy = ' '.join(f'{x:.9f}' for x in Rotation.from_matrix(new[:3, :3]).as_euler('xyz'))
        report[robot] = dict(pairs=len(pairs), kept=int(keep.sum()), spread_m=spread.tolist(), turn_deg=angle,
                             before_median_m=float(np.median(before)), after_median_m=float(np.median(error[keep])),
                             height_median_m=float(np.median(dz)), mount_before=[match.group(2), match.group(3)],
                             mount_after=[xyz, rpy], accepted=bool(good))
        np.savez(a.out / f'{robot}_pairs_{stamp}.npz', wrist=wrist, overhead=overhead)
        print(f'   mount xyz {match.group(2)} -> {xyz}\n   mount rpy {match.group(3)} -> {rpy}  accepted {good}')
        ok &= good
        if a.write and good:
            head = match.group(1).replace(
                match.group(1).strip().splitlines()[-1].strip(),
                f'<!-- Wrist mount: tilt/height from the floor (wrist_floor_fit.py), turn about the vertical and sideways '
                f'from the glove tags {time.strftime("%F")} {stamp} (wrist_glove_fit.py). Before: xyz="{match.group(2)}" '
                f'rpy="{match.group(3)}" -->')
            path.write_text(text[:match.start()] + head + f'<origin xyz="{xyz}" rpy="{rpy}" />' + text[match.end():])
            print(f'   written {path.relative_to(REPO)}')
    (a.out / f'result_{stamp}.json').write_text(json.dumps(report, indent=2) + '\n')
    print(f'report: {a.out / f"result_{stamp}.json"}')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
