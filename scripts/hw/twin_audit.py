#!/usr/bin/env python3
"""Score a recorded run against the cameras, independently of the twin (`fabric_run.sh audit <run_dir>`).

The twin's clearance is a prediction; the paper's safety number must come from the real sheet. This reads
the run's twin.npz, twin.depth.npz, estimate.npz and twin.cbf.jsonl(.gz) (run folder or its
/home/taha/fabric_hw_data copy) and reports:

  1. twin vs depth: signed distance of every recorded sheet depth point to the twin surface at that time
     (negative = real sheet below the twin), per camera, and a map over the sheet's material coordinates
  2. estimator vs depth: the same for the estimator's mesh (upsampled bilinearly)
  3. with a detected obstacle (cell/obstacle.yaml): the real sheet's clearance to the CBF capsule from depth
     (third-closest point per frame), the estimator's, and the twin's (CBF log), while commands were on;
     and how many frames had sheet depth points inside the obstacle's prism (likely contact; check images)

Writes audit.json into the run folder. No ROS graph, no GPU.
"""
import argparse
import gzip
import json
import sys
from pathlib import Path

import numpy as np
import yaml
from scipy.ndimage import zoom
from scipy.spatial import cKDTree

GATE_M = .15


def data_file(run, name, required=True):
    for folder in (run, Path('/home/taha/fabric_hw_data') / f'{run.parent.name}_{run.name}'):
        if (folder / name).exists():
            return folder / name
    if required:
        raise SystemExit(f'{name} not found for {run} (nor in /home/taha/fabric_hw_data)')
    return None


def surface(grid_q):
    """Flattened points and upward unit normals of a (rows, cols, 3) surface grid."""
    normal = np.cross(np.gradient(grid_q, axis=1), np.gradient(grid_q, axis=0))
    normal /= np.maximum(np.linalg.norm(normal, axis=2, keepdims=True), 1e-12)
    flat, normals = grid_q.reshape(-1, 3), normal.reshape(-1, 3)
    if normals[:, 2].mean() < 0:
        normals = -normals
    return flat, normals


def signed(flat, normals, points):
    distance, index = cKDTree(flat).query(points)
    keep = distance < GATE_M
    return np.einsum('ij,ij->i', points[keep] - flat[index[keep]], normals[index[keep]]), index[keep], keep


def stats(r):
    if not len(r):
        return None
    return dict(points=int(len(r)), median_mm=round(float(np.median(r)) * 1e3, 1),
                mad_mm=round(float(np.median(np.abs(r - np.median(r)))) * 1e3, 1),
                p95_abs_mm=round(float(np.percentile(np.abs(r), 95)) * 1e3, 1),
                over_30mm=round(float(np.mean(np.abs(r) > .03)), 3))


def capsule_distance(points, capsule):
    cx, cy = capsule['center'][:2]
    radius, height = capsule['radius'], capsule['cylinder_height'] + capsule.get('cap_height', 0.)
    rho = np.hypot(points[:, 0] - cx, points[:, 1] - cy)
    dz = points[:, 2] - height
    return np.where(dz > 0, np.where(rho <= radius, dz, np.hypot(rho - radius, dz)), rho - radius)


def inside_polygon(xy, polygon):
    x, y = xy[:, 0], xy[:, 1]
    inside = np.zeros(len(xy), bool)
    for (x1, y1), (x2, y2) in zip(polygon, np.roll(polygon, -1, axis=0)):
        crosses = (y1 > y) != (y2 > y)
        with np.errstate(divide='ignore', invalid='ignore'):
            at = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
        inside ^= crosses & (x < at)
    return inside


def deadman_intervals(run):
    """[(start_s, end_s)] epoch seconds with the deadman on and commands on, from <run>/auto_start.log (1 s resolution;
    2026-11-21: commands stay enabled after the last press until stop-go, and that idle tail is not the experiment)."""
    import re
    import time as _time
    path = run / 'auto_start.log'
    if not path.exists():
        return []
    day = run.parent.name[:10]
    out, start = [], None
    for line in path.read_text().splitlines():
        m = re.match(r'(\d\d:\d\d:\d\d) (.*)', line)
        if not m:
            continue
        t = _time.mktime(_time.strptime(f'{day} {m.group(1)}', '%Y-%m-%d %H:%M:%S'))
        msg = m.group(2)
        if start is None and (msg.startswith('deadman pressed: commands ON') or msg.startswith('deadman on: moving')
                              or msg.startswith('twin rebuilt')):  # 2026-12-07: start after the respawn
            start = t
        elif start is not None and (msg.startswith('deadman off') or msg.startswith('commands off')):
            out.append((start, t+1.)); start = None
    if start is not None:
        out.append((start, float('inf')))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', type=Path)
    ap.add_argument('--bins', type=int, default=6, help='material-coordinate map size')
    a = ap.parse_args()
    run = a.run.resolve()
    seg = (run / 'segmentation.txt').read_text() if (run / 'segmentation.txt').exists() else ''
    if 'Segmentation: none' in seg and data_file(run, 'twin.depth.npz', required=False) is None:
        # SAM=off (twin-only runs, 2026-12-09): no sheet depth was recorded, so there is nothing to compare the twin with
        result = dict(skipped='no sheet depth: SAM=off (segmentation none); twin-vs-depth and estimator audits not available')
        (run / 'audit.json').write_text(json.dumps(result, indent=1))
        print(json.dumps(result)); return
    twin = np.load(data_file(run, 'twin.npz'))
    depth = dict(np.load(data_file(run, 'twin.depth.npz')))  # decompress each array once, not per frame
    estimate_path = data_file(run, 'estimate.npz', required=False)
    offsets = np.r_[0, np.cumsum(depth['counts'])]
    uv = twin['uv'].astype(float)
    n = int(round(np.sqrt(len(uv))))
    grid = np.lexsort((uv[:, 0], uv[:, 1])).reshape(n, n)
    result = dict(run=str(run))

    # 1. twin vs depth, per camera and as a material map
    per_camera, bins = {}, a.bins
    cells = [[[] for _ in range(bins)] for _ in range(bins)]
    for j in range(len(depth['stamps_ns'])):
        k = int(np.argmin(abs(twin['times_ns'] - depth['stamps_ns'][j])))
        if abs(twin['times_ns'][k] - depth['stamps_ns'][j]) > .05e9:
            continue
        flat, normals = surface(twin['positions'][k].astype(float)[grid])
        r, index, _ = signed(flat, normals, depth['points'][offsets[j]:offsets[j + 1]].astype(float))
        per_camera.setdefault(int(depth['camera'][j]), []).append(r)
        where = uv[grid.reshape(-1)[index]]
        bu = np.minimum((where[:, 0] * bins).astype(int), bins - 1)
        bv = np.minimum((where[:, 1] * bins).astype(int), bins - 1)
        for row, col, value in zip(bv, bu, r):
            cells[row][col].append(value)
    result['twin_vs_depth'] = {str(c): stats(np.concatenate(v)) for c, v in per_camera.items()}
    result['twin_vs_depth_map_mm'] = [[round(float(np.median(c)) * 1e3) if len(c) > 50 else None for c in row] for row in cells]

    # 2. estimator vs depth
    estimate = None
    if estimate_path:
        estimate = np.load(estimate_path)
        use = ~estimate['predicted']
        e_ns, e_q = estimate['measurement_ns'][use], estimate['positions'][use]
        m = int(round(np.sqrt(e_q.shape[1])))
        per_camera = {}
        for j in range(len(depth['stamps_ns'])):
            k = int(np.argmin(abs(e_ns - depth['stamps_ns'][j])))
            if abs(e_ns[k] - depth['stamps_ns'][j]) > .05e9:
                continue
            q = e_q[k].reshape(m, m, 3)
            fine = np.stack([zoom(q[..., c], (n - 1) / (m - 1) + 1e-9, order=1) for c in range(3)], -1)
            flat, normals = surface(fine)
            r, _, _ = signed(flat, normals, depth['points'][offsets[j]:offsets[j + 1]].astype(float))
            per_camera.setdefault(int(depth['camera'][j]), []).append(r)
        result['estimate_vs_depth'] = {str(c): stats(np.concatenate(v)) for c, v in per_camera.items()}
        strain = np.linalg.norm(np.diff(e_q.reshape(-1, m, m, 3), axis=2), axis=-1) / (.84 / (m - 1)) - 1
        result['estimate_edge_strain_p95'] = round(float(np.percentile(strain, 95)), 3)

    # 3. clearance to the detected obstacle
    obstacle_file = run / 'cell' / 'obstacle.yaml'
    obstacle = yaml.safe_load(obstacle_file.read_text()).get('obstacle', {}) if obstacle_file.exists() else {}
    capsule = obstacle.get('capsule')
    dist, footprint, top = None, np.zeros((0, 2)), None
    if capsule:
        dist = lambda p: capsule_distance(p, capsule)   # noqa: E731
        prism = obstacle.get('prism') or {}
        footprint, top = np.array(prism.get('footprint', []), float), prism.get('top')
    else:
        # The virtual box of the run's twin.yaml (no detected obstacle in use, 2026-11-21): the same enclosing capsule the
        # CBF built (capsule_cbf.Capsule with the twin's cap settings), and the box itself as the "inside" check.
        twin_cfg = yaml.safe_load((run / 'cell' / 'twin.yaml').read_text()) if (run / 'cell' / 'twin.yaml').exists() else {}
        box = twin_cfg.get('obstacle') or {}
        # A box parked far below the floor is the "no obstacle" setting (NO_OBSTACLE / empty work area): nothing to audit.
        if box.get('half_extents') and float(box.get('center', [0, 0, 0])[2]) > -1.:
            from fabric_twin.vendor import use_capsule_cbf
            use_capsule_cbf()
            from capsule_cbf.capsule import Capsule
            from capsule_cbf.settings import Settings
            cbf_cfg = twin_cfg.get('cbf') or {}
            cap = Capsule(box['center'], box['half_extents'], cbf_cfg.get('top_cap_mode', Settings.top_cap_mode),
                          cbf_cfg.get('top_cap_radius_scale', Settings.top_cap_radius_scale))
            dist = lambda p: cap.distances(p, 0.)[0]   # noqa: E731
            (cx, cy, cz), (hx, hy, hz), yaw = box['center'], box['half_extents'], float(box.get('yaw', 0.))
            c, s_ = np.cos(yaw), np.sin(yaw)
            footprint = np.array([[cx+c*a-s_*b, cy+s_*a+c*b] for a, b in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))])
            top = cz+hz
            result['obstacle'] = dict(kind='virtual box (twin.yaml)', center=box['center'], half_extents=box['half_extents'])
    if dist is not None:
        cbf_path = run / 'twin.cbf.jsonl.gz' if (run / 'twin.cbf.jsonl.gz').exists() else run / 'twin.cbf.jsonl'
        rows = []
        with (gzip.open(cbf_path, 'rt') if cbf_path.suffix == '.gz' else open(cbf_path)) as f:
            for line in f:
                d = json.loads(line)
                if d.get('twin_time') is not None and d.get('min_clearance') is not None:
                    rows.append((d['twin_time'], d['min_clearance'], float(bool(d.get('commands_enabled')))))
        cbf = np.array(rows, float)
        real, inside_frames, inside_moving = [], 0, 0
        moving_iv = deadman_intervals(run)
        try:
            margin = float((yaml.safe_load((run / 'cell' / 'twin.yaml').read_text()).get('cbf') or {}).get('margin_m', .095))
        except (OSError, AttributeError, yaml.YAMLError):
            margin = .095
        for j in range(len(depth['stamps_ns'])):
            p = depth['points'][offsets[j]:offsets[j + 1]].astype(float)
            if len(p) < 50:
                continue
            t = depth['stamps_ns'][j] / 1e9
            k = int(np.argmin(abs(cbf[:, 0] - t)))
            if abs(cbf[k, 0] - t) > .1:
                continue
            real.append((np.sort(dist(p))[2], cbf[k, 1], cbf[k, 2], t))
            if len(footprint) >= 3 and cbf[k, 2] > 0:
                inside = inside_polygon(p[:, :2], footprint) & (p[:, 2] < top)
                inside_frames += int(inside.sum() >= 3)
                if inside.sum() >= 3 and any(a <= t <= b for a, b in moving_iv):
                    inside_moving += 1
        real = np.array(real)
        if len(real):   # every frame, commands on or off (a shadow run has them off)
            gap = real[:, 0] - real[:, 1]
            result['clearance_all_frames'] = dict(
                frames=int(len(real)), twin_min_m=round(float(real[:, 1].min()), 3),
                real_p5_m=round(float(np.percentile(real[:, 0], 5)), 3), real_min_m=round(float(real[:, 0].min()), 3),
                real_minus_twin_median_m=round(float(np.median(gap)), 3), real_minus_twin_p5_m=round(float(np.percentile(gap, 5)), 3))
        on = real[:, 2] > 0 if len(real) else np.zeros(0, bool)
        if on.any():
            gap = real[on, 0] - real[on, 1]
            result['clearance_commands_on'] = dict(
                frames=int(on.sum()), twin_min_m=round(float(real[on, 1].min()), 3),
                real_p5_m=round(float(np.percentile(real[on, 0], 5)), 3), real_min_m=round(float(real[on, 0].min()), 3),
                real_minus_twin_median_m=round(float(np.median(gap)), 3), real_minus_twin_p5_m=round(float(np.percentile(gap, 5)), 3),
                frames_real_below_zero=int((real[on, 0] < 0).sum()), frames_with_depth_inside_prism=inside_frames,
                note='real = third-closest sheet depth point to the CBF capsule per frame; check images before calling contact')
        moving = deadman_intervals(run)
        if len(real) and moving:
            # real[:, 3] = the depth frame's time; only frames with the deadman on (the experiment itself)
            mv = on & np.array([any(a <= t <= b for a, b in moving) for t in real[:, 3]])
            if mv.any():
                gap = real[mv, 0] - real[mv, 1]
                # Each interval clipped to the depth recording at both ends (2026-11-25: an interval past the recording's
                # end counted negative, e.g. live_164441 -82.8 s).
                lo, hi = real[:, 3].min(), real[:, 3].max()
                seconds = sum(max(0., min(b, hi) - max(a, lo)) for a, b in moving)
                result['clearance_moving'] = dict(
                    seconds=round(float(seconds), 1), frames=int(mv.sum()),
                    twin_min_m=round(float(real[mv, 1].min()), 3), real_p5_m=round(float(np.percentile(real[mv, 0], 5)), 3),
                    real_min_m=round(float(real[mv, 0].min()), 3), real_minus_twin_median_m=round(float(np.median(gap)), 3),
                    real_minus_twin_p5_m=round(float(np.percentile(gap, 5)), 3),
                    frames_real_below_zero=int((real[mv, 0] < 0).sum()), frames_real_within_margin=int((real[mv, 0] < margin).sum()),
                    margin_m=margin, frames_with_depth_inside_prism=inside_moving,
                    note='deadman on and commands on (auto_start.log, 1 s resolution)')
        if estimate is not None:
            ce = []
            for t, q in zip(e_ns / 1e9, e_q):
                k = int(np.argmin(abs(cbf[:, 0] - t)))
                if abs(cbf[k, 0] - t) < .1 and cbf[k, 2] > 0:
                    fine = np.stack([zoom(q.reshape(m, m, 3)[..., c], (n - 1) / (m - 1) + 1e-9, order=1) for c in range(3)], -1)
                    ce.append((dist(fine.reshape(-1, 3)).min(), cbf[k, 1]))
            if ce:
                ce = np.array(ce)
                result['estimate_clearance_commands_on'] = dict(p5_m=round(float(np.percentile(ce[:, 0], 5)), 3),
                                                                minus_twin_median_m=round(float(np.median(ce[:, 0] - ce[:, 1])), 3))
    print(json.dumps(result, indent=1))
    (run / 'audit.json').write_text(json.dumps(result, indent=1))
    print(f'written {run / "audit.json"}', file=sys.stderr)


if __name__ == '__main__':
    main()
