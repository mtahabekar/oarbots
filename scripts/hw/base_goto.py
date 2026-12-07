#!/usr/bin/env python3
"""Drive the Dingo bases to goal poses on a planned, collision-free path, under the tablet's toggle deadman.

    fabric_run.sh bases-goto plan --layout hw2            # plan only: map, paths and a preview; nothing moves
    fabric_run.sh bases-goto go   --layout hw2            # plan, then drive (deadman starts, stops, resumes)
    fabric_run.sh bases-goto go   blue=-0.71,-0.88,90 silver=0.69,-0.90,90
Run it through fabric_run.sh: it starts the tablet's deadman-only publisher, runs this script in the OMPL venv
(~/venvs/base_nav) on the session domain, and restores the tablet GUI afterwards.

How it works
- Poses: the NUC finds each robot's roof marker in every overhead frame (park_guide.py serve, staged from this
  checkout) and relays them on /park/poses. Between frames each pose is carried forward with the Dingo's own
  odometry (dingo/platform/odom/filtered, 50 Hz), which removes the ~0.1 s frame delay from the loop.
- Map: one overhead depth snapshot (depth_snapshot.py on the NUC, 2 s median) back-projected into the world
  (calibration.yaml) on a 2 cm grid. A cell is blocked when depth points stand 5 cm to 2.2 m above the floor,
  unknown when the camera saw nothing there (blocked, except where the floor is hidden only by a robot itself:
  that shadow is assumed free and drawn light blue in the preview). The robots are taken out of the depth map
  and put back as their own footprints, so a robot that moves leaves no ghost.
- Footprint: the Dingo (0.68 x 0.58 m) plus every link of its arm and mast where TF has them now (convex hull,
  links padded by 6 cm), so an arm at Home or at the grasp pose is accounted for as it is.
- Planning: OMPL RRT* in SE(2) (the Dingo-O is holonomic), shortest path with turning counted, every state
  checked against the map with --margin of clearance (default 8 cm) on the distance transform; the other robots
  are obstacles at their measured poses. Robots move one at a time in the order given; each is planned again
  from where it stands when its turn comes.
- Driving: carrot following along the path (progress from the robot's measured pose, never from time), at most
  --vmax m/s and --wmax rad/s with an acceleration ramp, then a fine approach to --tol (default 2 cm, 1.5 deg)
  held for 1.5 s. Off the path by more than 15 cm or 25 deg: stop and plan again from there.
- Deadman: the guard passes base commands only while the tablet's toggle deadman is on. Press to start; press
  again to stop at once; press again to carry on from where it stopped. The command ramps from zero after every
  resume. The script also stops (zero, then waits) on a pose older than 0.5 s or a marker not seen.

Safety notes: arms do not move (the guard's mode is held 'disabled', so the arm input is zero); the base speed
is also capped by the guard (0.15 m/s, 0.3 rad/s). The map is a snapshot: people and things that move into the
path afterwards are not seen, which is what the deadman is for. The Dingo's own E-stop is forwarded from the
tablet's E-stop as the stock GUI does, and set when that message is older than 0.25 s.

Outputs: experiments/hardware/sessions/<date>_bases/goto_<time>/ with plan.json, map.png (top view),
preview.jpg (the plan over the overhead image) and drive.csv (every control tick).
"""
import argparse
import csv
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import yaml
from scipy import ndimage
from scipy.spatial import ConvexHull

REPO = Path(__file__).resolve().parents[2]
HW = REPO / 'scripts' / 'hw'
CELL = REPO / 'experiments' / 'hardware' / 'cell'
WORLD = REPO / 'experiments' / 'hardware' / 'sessions' / '2026-11-17_world' / 'overhead_world.json'
LAYOUTS = CELL / 'base_layouts.yaml'
NUC = 'nuc@192.168.1.90'
ROBOTS = ('oarbot_blue', 'oarbot_silver')
FIT_BIAS = {'oarbot_blue': (0.0054, -0.0002, -1.12)}     # tilted plate: edge fit minus corners (base_check.py)

FOOT = (0.34, 0.29)              # Dingo-O half length, half width (park_guide.py)
LINK_PAD = 0.06                  # radius added around every arm/mast link origin
RES = 0.02                       # map cell (m)
H_MIN, H_MAX = 0.05, 2.2         # obstacle heights above the floor (m)
ROBOT_HEIGHT = 1.35              # for the shadow a robot casts in the overhead depth
YAW_WEIGHT = 0.3                 # m per rad in the path metric (turning counts as distance)
POSE_STALE = 1.5                 # s; odometry carries the pose between overhead frames (~2 Hz with a fitted marker)
CROSS_TRACK, YAW_TRACK = 0.15, math.radians(25)
LOOKAHEAD = 0.12                 # m along the path (metric above)
K_V, K_W = 1.0, 1.2              # 1/s
ACC_V, ACC_W = 0.15, 0.4         # m/s^2, rad/s^2
V_MIN, W_MIN = 0.012, 0.03       # drive deadband (park_drive.py)
SETTLE = 1.5
RATE = 20.0


def log(text):
    print(time.strftime('%H:%M:%S'), text, flush=True)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def quat_matrix(x, y, z, w):
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def robot_name(text):
    text = text.strip().lower()
    return text if text.startswith('oarbot_') else f'oarbot_{text}'


def parse_goals(args):
    goals = []
    if args.layout:
        layouts = yaml.safe_load(LAYOUTS.read_text())
        if args.layout not in layouts:
            sys.exit(f'layout {args.layout!r} not in {LAYOUTS.name}: {", ".join(layouts)}')
        lay = layouts[args.layout]
        for r in lay.get('order', [k for k in lay if k in ('blue', 'silver')]):
            x, y, yaw = lay[r]
            goals.append((robot_name(r), float(x), float(y), float(yaw)))
    for g in args.goals:
        r, _, v = g.partition('=')
        x, y, yaw = (float(s) for s in v.split(','))
        goals = [q for q in goals if q[0] != robot_name(r)] + [(robot_name(r), x, y, yaw)]
    if not goals:
        sys.exit('no goals: --layout NAME or robot=x,y,yaw_deg ...')
    for r, *_ in goals:
        if r not in ROBOTS:
            sys.exit(f'unknown robot {r}')
    return goals


# ---------------------------------------------------------------------------------------------- remote (NUC)
def lab_ssh():
    ssh = os.environ.get('LAB_SSH')
    if not ssh:
        sys.exit('LAB_SSH not set: run through scripts/hw/fabric_run.sh bases-goto')
    return ssh


def overhead_snapshot(seconds=2.0):
    """Median overhead depth (depth_snapshot.py on the NUC, in its session), as a dict of arrays."""
    import base64
    import io
    with open(HW / 'depth_snapshot.py') as fh:
        r = subprocess.run([str(HW / 'lab.sh'), 'session', 'nuc', 'exec', 'python3', '-', '/nuc', 'nuc/camera_base', str(seconds)],
                           stdin=fh, capture_output=True, text=True, timeout=90)
    line = next((ln for ln in r.stdout.splitlines() if ln.startswith('DEPTHNPZ:')), None)
    if line is None:
        sys.exit(f'overhead depth snapshot failed: {r.stderr.strip()[-400:]}')
    d = np.load(io.BytesIO(base64.b64decode(line[len('DEPTHNPZ:'):])), allow_pickle=True)
    return {k: d[k] for k in d.files}


class PoseServer:
    """park_guide.py serve + relay on the NUC (this checkout's copy), for /park/poses on the session domain."""

    def __init__(self, goals, hints=()):
        self.ssh = lab_ssh()
        self.stage = f'/dev/shm/base_goto_{time.strftime("%Y%m%d_%H%M%S")}'
        world = json.loads(WORLD.read_text())
        # park_guide fits a partly hidden marker first near its target, then follows it: a hint (where the robot
        # roughly stands) or else the goal.
        for r, x, y, yaw in list(goals) + list(hints):
            world['targets'][r] = [x, y, yaw]
        tmp = Path(f'/tmp/base_goto_{os.getpid()}')
        tmp.mkdir(exist_ok=True)
        (tmp / 'world.json').write_text(json.dumps(world))
        # lab.sh joins its arguments into one remote command line, so the two processes go in a staged script.
        (tmp / 'run.sh').write_text(f'python3 {self.stage}/park_guide.py serve {self.stage}/world.json &\n'
                                    f'python3 {self.stage}/park_guide.py relay - &\nwait\n')
        (tmp / 'park_guide.py').write_bytes((HW / 'park_guide.py').read_bytes())
        tar = subprocess.Popen(['tar', '-cf', '-', '-C', str(tmp), 'park_guide.py', 'world.json', 'run.sh'],
                               stdout=subprocess.PIPE)
        st = subprocess.run([self.ssh, NUC, f"mkdir -p '{self.stage}' && tar -xf - -C '{self.stage}'"], stdin=tar.stdout,
                            capture_output=True, text=True, timeout=30)
        tar.wait()
        for f in tmp.iterdir():
            f.unlink()
        tmp.rmdir()
        if st.returncode:
            sys.exit(f'could not stage park_guide on the NUC: {st.stderr.strip()[-200:]}')
        self.proc = subprocess.Popen([str(HW / 'lab.sh'), 'session', 'nuc', 'exec', 'bash', f'{self.stage}/run.sh'],
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def view(self):
        r = subprocess.run([self.ssh, NUC, 'cat /dev/shm/park.jpg'], capture_output=True, timeout=20)
        return r.stdout if r.stdout[:2] == b'\xff\xd8' else None

    def close(self):
        subprocess.run([self.ssh, NUC, f"pkill -f '[{self.stage[0]}]{self.stage[1:]}/'; rm -rf '{self.stage}'"],
                       capture_output=True, timeout=20)
        self.proc.terminate()


# ---------------------------------------------------------------------------------------------- geometry
def footprint_hull(link_xy):
    """Convex hull (base frame) of the Dingo rectangle and every link origin padded by LINK_PAD."""
    pts = [(a * FOOT[0], b * FOOT[1]) for a in (-1, 1) for b in (-1, 1)]
    ang = np.linspace(0, 2 * math.pi, 12, endpoint=False)
    for x, y in link_xy:
        pts += [(x + LINK_PAD * math.cos(t), y + LINK_PAD * math.sin(t)) for t in ang]
    pts = np.array(pts)
    return pts[ConvexHull(pts).vertices]


def polygon_samples(poly, step=0.03):
    """Points covering a convex polygon (interior grid and boundary), for clearance checks."""
    from matplotlib.path import Path as MPath
    lo, hi = poly.min(0), poly.max(0)
    gx, gy = np.meshgrid(np.arange(lo[0], hi[0] + step, step), np.arange(lo[1], hi[1] + step, step))
    grid = np.c_[gx.ravel(), gy.ravel()]
    inside = grid[MPath(poly).contains_points(grid)]
    edge = []
    for a, b in zip(poly, np.roll(poly, -1, 0)):
        n = max(2, int(np.linalg.norm(b - a) / (step / 2)))
        edge.append(a + (b - a) * np.linspace(0, 1, n, endpoint=False)[:, None])
    return np.vstack([inside] + edge)


def transform(pts, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return pts @ np.array([[c, s], [-s, c]]) + [x, y]


class CostMap:
    def __init__(self, snap, cal, robots_now, hulls, bounds, unknown_free=False, keep=(), robots_only=False):
        T = {t['child']: t for t in cal['transforms'] if t['parent'] == 'world'}
        tw = T[str(snap['root'])]
        W = np.eye(4); W[:3, :3] = quat_matrix(*tw['rotation_xyzw']); W[:3, 3] = tw['translation']
        self.camera = (W @ snap['T_root_depth'])[:3, 3]
        import cv2
        v, u = np.nonzero(snap['depth'] > 0)
        z = snap['depth'][v, u].astype(float)
        xy = cv2.undistortPoints(np.stack([u, v], 1).astype(np.float64).reshape(-1, 1, 2), snap['K'], snap['D']).reshape(-1, 2)
        P = (np.c_[xy * z[:, None], z, np.ones_like(z)] @ (W @ snap['T_root_depth']).T)[:, :3]
        if bounds is None:      # what the depth camera saw, and the robots and goals with 1 m around them
            floor = P[np.abs(P[:, 2]) < 0.05, :2]
            lo, hi = np.percentile(floor, 0.5, 0), np.percentile(floor, 99.5, 0)
            extra = np.array([q[:2] for q in list(robots_now.values()) + list(keep)])
            bounds = (np.minimum(lo, extra.min(0) - 1.0), np.maximum(hi, extra.max(0) + 1.0))
        self.lo = np.maximum(np.array(bounds[0], float), -4.0)
        self.shape = tuple(np.ceil((np.minimum(np.array(bounds[1], float), 4.0) - self.lo) / RES).astype(int))
        ij = np.floor((P[:, :2] - self.lo) / RES).astype(int)
        ok = np.all((ij >= 0) & (ij < self.shape), 1)
        P, ij = P[ok], ij[ok]
        seen = np.zeros(self.shape, int)
        high = np.zeros(self.shape, int)
        np.add.at(seen, (ij[:, 0], ij[:, 1]), 1)
        tall = (P[:, 2] > H_MIN) & (P[:, 2] < H_MAX)
        np.add.at(high, (ij[tall, 0], ij[tall, 1]), 1)
        self.seen = ndimage.binary_closing(seen > 0, iterations=2)
        blocked = high >= 3
        # Robots out of the depth map (padded), back in as footprints below; their shadows assumed free.
        self.assumed = np.zeros(self.shape, bool)
        for r, (x, y, yaw) in robots_now.items():
            poly = transform(hulls[r], x, y, yaw)
            blocked &= ~self.raster(poly, pad=0.10)
            for h in np.linspace(0.1, ROBOT_HEIGHT, 8):        # floor hidden by the robot, seen from the camera
                k = self.camera[2] / (self.camera[2] - h)
                shadow = self.camera[:2] + (poly - self.camera[:2]) * k
                self.assumed |= self.raster(np.vstack([poly, shadow]), hull=True) & ~self.seen
        self.depth_blocked = blocked
        self.unknown = ~self.seen & ~self.assumed
        if robots_only:         # --obstacles robots: nothing from depth, only the other robots
            self.depth_blocked = np.zeros(self.shape, bool)
            self.assumed = np.zeros(self.shape, bool)
            self.unknown = np.zeros(self.shape, bool)
        if unknown_free:        # --unknown free: unseen floor counts as free (shown hatched in the preview)
            self.assumed |= self.unknown
            self.unknown = np.zeros(self.shape, bool)
        self.hulls = hulls

    def raster(self, poly, pad=0.0, hull=False):
        from matplotlib.path import Path as MPath
        poly = np.asarray(poly, float)
        if hull:
            poly = poly[ConvexHull(poly).vertices]
        if pad:
            c = poly.mean(0)
            d = poly - c
            poly = c + d * (1 + pad / np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-6))
        gi, gj = np.meshgrid(np.arange(self.shape[0]), np.arange(self.shape[1]), indexing='ij')
        centres = np.c_[gi.ravel(), gj.ravel()] * RES + self.lo + RES / 2
        lo, hi = poly.min(0), poly.max(0)
        near = np.all((centres >= lo - RES) & (centres <= hi + RES), 1)
        out = np.zeros(gi.size, bool)
        out[near] = MPath(poly).contains_points(centres[near])
        return out.reshape(self.shape)

    def with_robots(self, others):
        """Distance (m) to the nearest blocked cell, with the other robots as footprints."""
        blocked = self.depth_blocked | self.unknown
        for r, (x, y, yaw) in others.items():
            blocked = blocked | self.raster(transform(self.hulls[r], x, y, yaw))
        self.blocked = blocked
        self.clear = ndimage.distance_transform_edt(~blocked) * RES
        return self.clear

    def clearance(self, samples, x, y, yaw):
        p = transform(samples, x, y, yaw)
        ij = np.floor((p - self.lo) / RES).astype(int)
        if np.any(ij < 0) or np.any(ij[:, 0] >= self.shape[0]) or np.any(ij[:, 1] >= self.shape[1]):
            return 0.0
        return float(self.clear[ij[:, 0], ij[:, 1]].min())


# ---------------------------------------------------------------------------------------------- planning
def plan(cmap, samples, start, goal, margin, seconds):
    from ompl import base as ob, geometric as og
    start_clear = cmap.clearance(samples, *start)
    goal_clear = cmap.clearance(samples, *goal)
    if goal_clear < margin:
        return None, f'goal blocked: clearance {goal_clear*100:.1f} cm < margin {margin*100:.0f} cm'
    # A robot already closer than the margin to something may leave: near its start the margin is what it has.
    near_margin = min(margin, 0.9 * start_clear)
    sx, sy = start[:2]

    def valid(st):
        x, y, yaw = st.getX(), st.getY(), st.getYaw()
        m = near_margin if math.hypot(x - sx, y - sy) < 0.3 else margin
        return cmap.clearance(samples, x, y, yaw) >= m

    space = ob.SE2StateSpace()
    b = ob.RealVectorBounds(2)
    hi = cmap.lo + np.array(cmap.shape) * RES
    b.setLow(0, cmap.lo[0]); b.setHigh(0, hi[0]); b.setLow(1, cmap.lo[1]); b.setHigh(1, hi[1])
    space.setBounds(b)
    space.setSubspaceWeight(1, YAW_WEIGHT)
    ss = og.SimpleSetup(space)
    ss.setStateValidityChecker(valid)
    ss.getSpaceInformation().setStateValidityCheckingResolution(0.004)
    a, g = space.allocState(), space.allocState()
    a.setX(start[0]); a.setY(start[1]); a.setYaw(wrap(start[2]))
    g.setX(goal[0]); g.setY(goal[1]); g.setYaw(wrap(goal[2]))
    ss.setStartAndGoalStates(a, g, 0.005)
    ss.setPlanner(og.RRTstar(ss.getSpaceInformation()))
    if not ss.solve(seconds) or not ss.haveExactSolutionPath():
        return None, (f'no path found (clearance at the start {start_clear*100:.1f} cm, at the goal {goal_clear*100:.1f} cm; '
                      'something in the way? a smaller --margin, another order, or clear the way)')
    ss.simplifySolution(1.0)
    p = ss.getSolutionPath()
    raw = [(p.getState(i).getX(), p.getState(i).getY(), p.getState(i).getYaw()) for i in range(p.getStateCount())]
    path = densify(raw)
    worst = min(cmap.clearance(samples, *q) for q in path)
    return path, f'{path_length(path):.2f} m (with turning), {len(raw)} waypoints, min clearance {worst*100:.1f} cm'


def plan_via(cmap, samples, start, goal, vias, margin, seconds):
    """Plan start -> each via (x, y; heading that of the goal) -> goal, joined into one path."""
    points = [tuple(start)] + [(vx, vy, goal[2]) for vx, vy in vias] + [tuple(goal)]
    parts, notes = [], []
    for a, b in zip(points[:-1], points[1:]):
        p, msg = plan(cmap, samples, a, b, margin, seconds)
        if p is None:
            return None, f'leg to ({b[0]:+.2f}, {b[1]:+.2f}): {msg}'
        parts.append(p if not parts else p[1:])
        notes.append(msg.split(',')[0])
    path = np.vstack(parts)
    worst = min(cmap.clearance(samples, *q) for q in path)
    return path, f'{path_length(path):.2f} m (with turning) via {len(vias)} waypoint(s) ({"; ".join(notes)}), min clearance {worst*100:.1f} cm'


def densify(raw, step=0.01):
    out = [np.array(raw[0], float)]
    for a, b in zip(raw[:-1], raw[1:]):
        a, b = np.array(a, float), np.array(b, float)
        d = wrap(b[2] - a[2])
        n = max(1, int(math.hypot(math.hypot(*(b[:2] - a[:2])), YAW_WEIGHT * d) / step))
        for t in np.linspace(0, 1, n + 1)[1:]:
            out.append(np.array([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), out[-1][2] + d / n]))
    return np.array(out)


def path_length(path):
    d = np.diff(path, axis=0)
    return float(np.sum(np.hypot(np.hypot(d[:, 0], d[:, 1]), YAW_WEIGHT * d[:, 2])))


# ---------------------------------------------------------------------------------------------- preview
def draw_map(cmap, robots_now, paths, goals, out):
    import cv2
    img = np.full(cmap.shape + (3,), 255, np.uint8)
    img[cmap.unknown] = (150, 150, 150)
    img[cmap.assumed] = (255, 220, 170)
    img[cmap.depth_blocked] = (0, 0, 0)

    def px(p):  # world xy -> image (column = y, row = x so the view matches the overhead image)
        ij = (np.asarray(p) - cmap.lo) / RES
        return np.c_[ij[..., 1], ij[..., 0]].astype(np.int32)
    for r, (x, y, yaw) in robots_now.items():
        cv2.polylines(img, [px(transform(cmap.hulls[r], x, y, yaw))], True, (0, 0, 255), 2)
    for r, x, y, yaw in goals:
        cv2.polylines(img, [px(transform(cmap.hulls[r], x, y, math.radians(yaw)))], True, (0, 170, 0), 2)
    for r, path in paths.items():
        cv2.polylines(img, [px(path[:, :2])], False, (255, 0, 255), 2)
        for q in path[::40]:
            cv2.polylines(img, [px(transform(cmap.hulls[r], *q))], True, (255, 150, 255), 1)
    img = cv2.resize(img, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
    cv2.putText(img, 'black blocked, grey unseen, light blue hidden by a robot (assumed free); red now, green goal, '
                'magenta path', (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 200), 1)
    cv2.imwrite(str(out), img)


def draw_overhead(jpg, cmap, robots_now, paths, goals, out):
    import cv2
    w = json.loads(WORLD.read_text())
    K, D = np.array(w['K']), np.array(w['D'])
    O, R = np.array(w['origin_in_camera']), np.array(w['axes_in_camera_columns_xyz'])
    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
    s = img.shape[1] / w['image_size'][0]

    def px(xy, z=0.0):
        Pw = np.c_[np.asarray(xy, float), np.full(len(xy), z)]
        Pc = (O[:, None] + R @ Pw.T).T
        return (cv2.projectPoints(Pc, np.zeros(3), np.zeros(3), K, D)[0].reshape(-1, 2) * s).astype(np.int32)
    for r, x, y, yaw in goals:
        cv2.polylines(img, [px(transform(cmap.hulls[r], x, y, math.radians(yaw)))], True, (0, 200, 0), 2)
    for r, path in paths.items():
        cv2.polylines(img, [px(path[:, :2])], False, (255, 0, 255), 2)
    cv2.imwrite(str(out), img)


# ---------------------------------------------------------------------------------------------- ROS side
class Base:
    def __init__(self, args, goals):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from geometry_msgs.msg import TwistStamped
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Bool, String
        from diagnostic_msgs.msg import DiagnosticArray
        import tf2_ros
        self.rclpy, self.TwistStamped, self.Bool, self.String = rclpy, TwistStamped, Bool, String
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)     # Ctrl+C reaches our cleanup, ROS still up
        self.node = n = Node('base_goto')
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf, n)
        self.poses = {'stamp': None, 'poses': {}, 'how': {}}
        self.odom = {r: [] for r in ROBOTS}
        self.deadman = None
        self.estop_time = float('-inf')
        self.guard_msg = {}
        n.create_subscription(String, '/park/poses', self.on_poses, 10)
        n.create_subscription(Bool, '/tablet_gui/deadman', lambda m: setattr(self, 'deadman', m.data), 10)
        n.create_subscription(Bool, '/tablet_gui/e_stop', self.on_estop, 10)
        for r in ROBOTS:
            n.create_subscription(Odometry, f'/{r}/dingo/platform/odom/filtered', lambda m, r=r: self.on_odom(r, m),
                                  qos_profile_sensor_data)
            n.create_subscription(DiagnosticArray, f'/{r}/diagnostics', lambda m, r=r: [
                self.guard_msg.__setitem__(r, s.message) for s in m.status if s.name.endswith('command_guard')], 10)
        self.cmd = {r: n.create_publisher(TwistStamped, f'/{r}/commands/teleop/base', 1) for r in ROBOTS}
        self.enable = {r: n.create_publisher(Bool, f'/{r}/base_enable', 1) for r in ROBOTS}
        self.mode = {r: n.create_publisher(String, f'/{r}/control_mode', 1) for r in ROBOTS}
        self.dingo_estop = {r: n.create_publisher(Bool, f'/{r}/dingo/platform/emergency_stop', 10) for r in ROBOTS}
        self.active = None
        self.want = {r: (0.0, 0.0, 0.0) for r in ROBOTS}
        n.create_timer(0.05, self.heartbeat)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=min(0.02, max(0.0, end - time.monotonic())))

    def on_poses(self, msg):
        try:
            d = json.loads(msg.data)
            self.poses = {'stamp': d['stamp'], 'poses': d['poses'], 'how': d.get('how', {}), 'recv': time.time()}
        except (ValueError, KeyError):
            pass

    def on_odom(self, r, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom[r].append((time.time(), m.pose.pose.position.x, m.pose.pose.position.y, yaw))
        if len(self.odom[r]) > 400:
            del self.odom[r][:100]

    def on_estop(self, msg):
        self.estop_time = time.monotonic()
        for pub in self.dingo_estop.values():
            pub.publish(self.Bool(data=msg.data))

    def heartbeat(self):
        """20 Hz: mode 'disabled' (no arm input; the base takes the teleop input), enable and command."""
        if time.monotonic() - self.estop_time > 0.25:
            for pub in self.dingo_estop.values():
                pub.publish(self.Bool(data=True))
        for r in ROBOTS:
            self.mode[r].publish(self.String(data='disabled'))
            self.enable[r].publish(self.Bool(data=r == self.active))
            msg = self.TwistStamped()
            # Stamped 20 ms in the past: the guard drops commands from its future (helper clocks within ~1 ms).
            msg.header.stamp = (self.node.get_clock().now() - self.rclpy.duration.Duration(seconds=0.02)).to_msg()
            msg.header.frame_id = f'{r}/base_link'
            vx, vy, wz = self.want[r] if r == self.active else (0.0, 0.0, 0.0)
            msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = vx, vy, wz
            self.cmd[r].publish(msg)

    def pose(self, r, predict=True):
        """(x, y, yaw rad, age s, how) from the overhead, carried forward by odometry; None if not seen."""
        p, stamp = self.poses['poses'].get(r), self.poses['stamp']
        if p is None or stamp is None:
            return None
        how = self.poses['how'].get(r, 'marker')
        x, y, yawd = p
        if how.startswith('fit') and r in FIT_BIAS:
            bx, by, byaw = FIT_BIAS[r]
            x, y, yawd = x - bx, y - by, yawd - byaw
        yaw = math.radians(yawd)
        age = time.time() - stamp
        od = self.odom[r]
        if predict and od and od[-1][0] - stamp > 0 and od[0][0] <= stamp:
            k = min(range(len(od)), key=lambda i: abs(od[i][0] - stamp))
            _, ox0, oy0, oth0 = od[k]
            _, ox1, oy1, oth1 = od[-1]
            c, s = math.cos(-oth0), math.sin(-oth0)
            dx, dy = c * (ox1 - ox0) - s * (oy1 - oy0), s * (ox1 - ox0) + c * (oy1 - oy0)   # in the base frame
            c, s = math.cos(yaw), math.sin(yaw)
            x, y, yaw = x + c * dx - s * dy, y + s * dx + c * dy, yaw + wrap(oth1 - oth0)
        return x, y, wrap(yaw), age, how

    def links(self, r):
        """xy of every link origin of robot r in its base_link (arm, mast, cameras), from TF now."""
        from rclpy.time import Time
        frames = [f.split()[1] for f in self.tf.all_frames_as_string().split('\n') if f.startswith('Frame ')]
        out = []
        for f in frames:
            if not f.startswith(f'{r}/') or f == f'{r}/base_link' or 'wheel' in f:
                continue
            try:
                t = self.tf.lookup_transform(f'{r}/base_link', f, Time()).transform.translation
            except Exception:
                continue
            if t.z > -0.05:
                out.append((t.x, t.y))
        return out

    def close(self):
        self.active = None
        try:
            for _ in range(6):
                self.heartbeat()
                for pub in self.dingo_estop.values():
                    pub.publish(self.Bool(data=True))
                time.sleep(0.05)
            self.node.destroy_node()
        finally:
            self.rclpy.try_shutdown()


# ---------------------------------------------------------------------------------------------- driving
class Driver:
    def __init__(self, base, args, writer):
        self.b, self.a, self.w = base, args, writer

    def drive(self, r, path, cmap, samples, goal, replan):
        b, a = self.b, self.a
        name = r.replace('oarbot_', '').capitalize()
        s = np.concatenate([[0], np.cumsum(np.hypot(np.hypot(*np.diff(path[:, :2], axis=0).T), YAW_WEIGHT * np.diff(path[:, 2])))])
        idx, v_cmd, settled, near_since, last_log, was_on, last_why = 0, np.zeros(3), None, None, 0.0, None, ''
        tol_m, tol_rad = a.tol[0], math.radians(a.tol[1])
        b.active = r
        log(f'{name}: ready, {s[-1]:.2f} m of path. Deadman: press to start, press again to stop, press to resume.')
        while True:
            b.spin(1.0 / RATE)
            on = bool(b.deadman)
            if on != was_on:
                log(f'{name}: deadman {"ON: moving" if on else "OFF: stopped"}')
                was_on = on
            guard = b.guard_msg.get(r, '')
            if 'Multiple' in guard:
                b.want[r] = (0., 0., 0.)
                return f'{name}: guard reports several command publishers (tablet GUI still running?): stopped'
            p = b.pose(r)
            why = ''
            if p is None:
                why = 'marker not seen'
            elif p[3] > POSE_STALE:
                why = f'pose {p[3]:.1f} s old'
            if why:
                b.want[r], v_cmd = (0., 0., 0.), np.zeros(3)
                if why.split()[0] != last_why.split(' ')[0]:
                    log(f'{name}: holding still: {why}')
                last_why = why
                continue
            last_why = ''
            x, y, yaw = p[:3]
            # progress: nearest path sample ahead of the last one (a short look back allowed)
            lo, hi = max(0, idx - 20), min(len(path), idx + 200)
            seg = path[lo:hi]
            d = np.hypot(np.hypot(seg[:, 0] - x, seg[:, 1] - y), YAW_WEIGHT * np.vectorize(wrap)(seg[:, 2] - yaw))
            idx = max(idx, lo + int(np.argmin(d)))
            ex = math.hypot(path[idx, 0] - x, path[idx, 1] - y)
            eyaw = abs(wrap(path[idx, 2] - yaw))
            gx, gy, gyaw = goal
            dist, turn = math.hypot(gx - x, gy - y), wrap(gyaw - yaw)
            final = s[-1] - s[idx] < 0.08
            if not final and (ex > CROSS_TRACK or eyaw > YAW_TRACK):
                b.want[r], v_cmd = (0., 0., 0.), np.zeros(3)
                log(f'{name}: {ex*100:.0f} cm / {math.degrees(eyaw):.0f} deg off the path: planning again from here')
                path = replan(r, (x, y, yaw))
                if path is None:
                    return f'{name}: no new path; stopped'
                s = np.concatenate([[0], np.cumsum(np.hypot(np.hypot(*np.diff(path[:, :2], axis=0).T), YAW_WEIGHT * np.diff(path[:, 2])))])
                idx = 0
                continue
            if final:
                # fine approach (as park_drive): straight to the goal, deadband minima, then settle
                if dist < tol_m and abs(turn) < tol_rad:
                    want = np.zeros(3)
                    settled = settled or time.time()
                    if time.time() - settled > SETTLE:
                        b.want[r] = (0., 0., 0.)
                        log(f'{name}: arrived at ({x:+.3f}, {y:+.3f}) {math.degrees(yaw):+.1f} deg; error {dist*100:.1f} cm, '
                            f'{math.degrees(turn):+.1f} deg')
                        return None
                else:
                    settled = None
                    near = dist < 1.5 * tol_m and abs(turn) < 1.5 * tol_rad
                    near_since = (near_since or time.time()) if near else None
                    if near_since and time.time() - near_since > 6.0:
                        tol_m, tol_rad = 1.5 * a.tol[0], 1.5 * math.radians(a.tol[1])
                    vw = np.array([gx - x, gy - y]) * K_V
                    sp = np.linalg.norm(vw)
                    if dist >= tol_m:
                        vw = vw / sp * min(a.vmax / 2, max(V_MIN, sp))
                    else:
                        vw = np.zeros(2)
                    wz = math.copysign(min(a.wmax / 2, max(W_MIN, K_W * abs(turn))), turn) if abs(turn) >= tol_rad else 0.0
                    want = np.r_[vw, wz]
            else:
                settled = None
                k = int(np.searchsorted(s, s[idx] + LOOKAHEAD))
                cx, cy, cyaw = path[min(k, len(path) - 1)]
                vw = np.array([cx - x, cy - y]) * K_V / max(LOOKAHEAD, 1e-3) * a.vmax
                sp = np.linalg.norm(vw)
                if sp > a.vmax:
                    vw *= a.vmax / sp
                wz = float(np.clip(K_W * wrap(cyaw - yaw) * 2, -a.wmax, a.wmax))
                want = np.r_[vw, wz]
            if not on:
                v_cmd = np.zeros(3)            # ramp from zero after every resume
            dt = 1.0 / RATE
            dv = np.clip(want[:2] - v_cmd[:2], -ACC_V * dt, ACC_V * dt)
            dw = float(np.clip(want[2] - v_cmd[2], -ACC_W * dt, ACC_W * dt))
            v_cmd = np.r_[v_cmd[:2] + dv, v_cmd[2] + dw] if on else np.zeros(3)
            c, sn = math.cos(yaw), math.sin(yaw)
            fwd, left = c * v_cmd[0] + sn * v_cmd[1], -sn * v_cmd[0] + c * v_cmd[1]
            b.want[r] = (fwd, left, v_cmd[2])
            self.w.writerow([f'{time.time():.3f}', r, int(on), 'final' if final else 'path', f'{x:.4f}', f'{y:.4f}',
                             f'{math.degrees(yaw):.2f}', f'{p[3]:.3f}', p[4], idx, f'{ex:.4f}', f'{fwd:.4f}', f'{left:.4f}',
                             f'{v_cmd[2]:.4f}', guard])
            if time.time() - last_log > 2.0 and on:
                log(f'{name}: {"fine" if final else "path"} {100*s[idx]/max(s[-1],1e-6):3.0f}% | at ({x:+.3f}, {y:+.3f}) '
                    f'{math.degrees(yaw):+.1f} deg | to goal {dist*100:.1f} cm {math.degrees(turn):+.1f} deg | '
                    f'off path {ex*100:.1f} cm | cmd {fwd:+.3f} {left:+.3f} {v_cmd[2]:+.3f}')
                last_log = time.time()


# ---------------------------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('mode', choices=('plan', 'go'))
    ap.add_argument('goals', nargs='*', help='robot=x,y,yaw_deg in the world frame (blue / silver)')
    ap.add_argument('--layout', help=f'named goals from {LAYOUTS.relative_to(REPO)}')
    ap.add_argument('--margin', type=float, default=0.08, help='clearance to obstacles and the other robot (m)')
    ap.add_argument('--vmax', type=float, default=0.10, help='m/s (guard cap 0.15)')
    ap.add_argument('--wmax', type=float, default=0.25, help='rad/s (guard cap 0.3)')
    ap.add_argument('--tol', type=lambda t: tuple(float(v) for v in t.split(',')), default=(0.02, 1.5), help='m,deg')
    ap.add_argument('--plan-seconds', type=float, default=3.0)
    ap.add_argument('--hint', action='append', default=[], metavar='ROBOT=X,Y,YAW',
                    help='rough pose of a robot whose roof marker is partly hidden (within ~20 cm, 15 deg)')
    ap.add_argument('--bounds', type=float, nargs=4, default=None, metavar=('XMIN', 'YMIN', 'XMAX', 'YMAX'),
                    help='map extent in the world (default: what the overhead depth sees, plus 1 m around robots/goals)')
    ap.add_argument('--via', action='append', default=[], metavar='ROBOT=X,Y',
                    help='route a robot through a world point (repeat for several, in order), e.g. to pass the other '
                         'robot on a chosen side')
    ap.add_argument('--obstacles', choices=('depth', 'robots'), default='depth',
                    help='depth: the overhead depth map and the other robots (default); robots: only the other robots '
                         '(people walking around; the operator watches the whole floor)')
    ap.add_argument('--unknown', choices=('blocked', 'free'), default='blocked',
                    help='floor the overhead depth does not see (outside its view): blocked (default) or free; '
                         'with free, watch those parts of the path (light blue in map.png)')
    args = ap.parse_args()
    goals = parse_goals(args)
    args.vmax, args.wmax = min(args.vmax, 0.15), min(args.wmax, 0.3)
    out = REPO / 'experiments' / 'hardware' / 'sessions' / f'{time.strftime("%Y-%m-%d")}_bases' / f'goto_{time.strftime("%H%M%S")}'
    out.mkdir(parents=True, exist_ok=True)
    log(f'goals {[(r, x, y, yaw) for r, x, y, yaw in goals]} -> {out.relative_to(REPO)}')

    vias = {}
    for v in args.via:
        r, _, xy = v.partition('=')
        vias.setdefault(robot_name(r), []).append(tuple(float(t) for t in xy.split(',')))
    hints = []
    for h in args.hint:
        r, _, v = h.partition('=')
        hints.append((robot_name(r), *(float(t) for t in v.split(','))))
    server = PoseServer(goals, hints)
    base = Base(args, goals)
    try:
        log('waiting for both robots in the overhead (park_guide on the NUC) and TF ...')
        end = time.monotonic() + 40
        while time.monotonic() < end and not all(base.pose(r, False) for r in ROBOTS):
            base.spin(0.2)
        now = {r: base.pose(r, False) for r in ROBOTS}
        missing = [r for r, p in now.items() if p is None]
        if missing:
            jpg = server.view()
            if jpg:
                (out / 'overhead.jpg').write_bytes(jpg)
            sys.exit(f'not seen in the overhead: {", ".join(missing)} (roof marker hidden or out of view?) '
                     f'see {out.relative_to(REPO)}/overhead.jpg')
        base.spin(1.0)
        hulls = {}
        for r in ROBOTS:
            pts = base.links(r)
            if len(pts) < 5:
                sys.exit(f'{r}: no arm links in TF (is its session running?)')
            hulls[r] = footprint_hull(pts)
        robots_now = {r: p[:3] for r, p in now.items()}
        for r, (x, y, yaw) in robots_now.items():
            log(f'{r}: at ({x:+.3f}, {y:+.3f}) {math.degrees(yaw):+.1f} deg ({now[r][4]}); footprint '
                f'{np.ptp(hulls[r][:, 0]):.2f} x {np.ptp(hulls[r][:, 1]):.2f} m with its arm as it is now')
        ext = dict(robots_now, **{f'goal_{r}': (x, y, 0.0) for r, x, y, _ in goals})
        bounds = (args.bounds[:2], args.bounds[2:]) if args.bounds else None
        log('overhead depth snapshot for the map ...')
        snap = overhead_snapshot()
        cal = yaml.safe_load((CELL / 'calibration.yaml').read_text())
        cmap = CostMap(snap, cal, robots_now, hulls, bounds, args.unknown == 'free', keep=list(ext.values()), robots_only=args.obstacles == 'robots')
        if bounds is None:
            pts = np.array([q[:2] for q in ext.values()])
            if np.any(pts < cmap.lo) or np.any(pts >= cmap.lo + np.array(cmap.shape) * RES):
                sys.exit('a robot or goal lies outside the map: give --bounds')
        samples = {r: polygon_samples(h) for r, h in hulls.items()}

        positions, paths, report = dict(robots_now), {}, {'goals': goals, 'start': robots_now, 'margin': args.margin}
        for r, gx, gy, gyaw in goals:
            others = {o: q for o, q in positions.items() if o != r}
            cmap.with_robots(others)
            goal = (gx, gy, math.radians(gyaw))
            path, msg = plan_via(cmap, samples[r], positions[r], goal, vias.get(r, []), args.margin, args.plan_seconds)
            log(f'{r}: {msg}')
            if path is None:
                draw_map(cmap, robots_now, paths, goals, out / 'map.png')
                if args.mode == 'plan' or r == goals[0][0]:
                    sys.exit(f'planning failed for {r}; map in {out.relative_to(REPO)}/map.png')
                log(f'{r}: planned again with a fresh map when its turn comes (someone standing there now?)')
                positions[r] = goal
                continue
            paths[r] = path
            positions[r] = goal                                  # later robots plan around it at its goal
            report[r] = {'path': path[::10].round(4).tolist(), 'summary': msg}
        (out / 'plan.json').write_text(json.dumps(report, indent=1, default=lambda o: list(o)))
        draw_map(cmap, robots_now, paths, goals, out / 'map.png')
        jpg = server.view()
        if jpg:
            draw_overhead(jpg, cmap, robots_now, paths, goals, out / 'preview.jpg')
        log(f'plan saved: {out.relative_to(REPO)}/map.png, preview.jpg')
        if args.mode == 'plan':
            return

        with open(out / 'drive.csv', 'w', newline='') as fh:
            w = csv.writer(fh)
            w.writerow(['t', 'robot', 'deadman', 'phase', 'x', 'y', 'yaw_deg', 'pose_age', 'how', 'idx', 'off_path_m',
                        'cmd_fwd', 'cmd_left', 'cmd_wz', 'guard'])
            driver = Driver(base, args, w)
            for n_, (r, gx, gy, gyaw) in enumerate(goals):
                goal = (gx, gy, math.radians(gyaw))
                # plan again from where it stands now, around the others where they are now, on a fresh map
                if n_:
                    log(f'{r}: fresh overhead depth for its map (people move) ...')
                    cur0 = {o: base.pose(o, False)[:3] for o in ROBOTS}
                    cmap = CostMap(overhead_snapshot(), cal, cur0, hulls, bounds, args.unknown == 'free', keep=list(ext.values()), robots_only=args.obstacles == 'robots')
                    draw_map(cmap, cur0, {}, goals, out / f'map_{r}.png')
                p = base.pose(r, False)
                cur = {o: base.pose(o, False)[:3] for o in ROBOTS if base.pose(o, False)}
                cmap.with_robots({o: q for o, q in cur.items() if o != r})

                def replan(robot, start, goal=goal):
                    cur = {o: base.pose(o, False)[:3] for o in ROBOTS if o != robot and base.pose(o, False)}
                    cmap.with_robots(cur)
                    ahead = [v for v in vias.get(robot, [])
                             if math.hypot(v[0] - goal[0], v[1] - goal[1]) < math.hypot(start[0] - goal[0], start[1] - goal[1])]
                    pth, m = plan_via(cmap, samples[robot], start, goal, ahead, args.margin, args.plan_seconds)
                    log(f'{robot}: {m}')
                    return pth
                path, msg = plan_via(cmap, samples[r], p[:3], goal, vias.get(r, []), args.margin, args.plan_seconds)
                log(f'{r}: {msg}')
                if path is None:
                    sys.exit(f'{r}: no path from where it stands now (map: {out.relative_to(REPO)}/map_{r}.png)')
                err = driver.drive(r, path, cmap, samples[r], goal, replan)
                base.active = None
                if err:
                    sys.exit(err)
            log('all bases at their goals. Press the deadman once more to turn it off.')
    except KeyboardInterrupt:
        log('Ctrl+C: stopping')
    finally:
        try:
            base.close()
        finally:
            server.close()


if __name__ == '__main__':
    main()
