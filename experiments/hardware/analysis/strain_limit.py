#!/usr/bin/env python3
"""Strain at the robot grips in recorded carries: the camera estimate (the real sheet) and the twin (8 Dec 2026).

Purpose: a strain limit for the CBF strain rows from measured data instead of the 2 % placeholder
(capsule_cbf/settings.py: "policy limits, not measured failure strains"). User, 8 Dec: set the limit from measured
data and test it.

For every recorded frame inside the deadman motion intervals, in a band around each ROBOT grip (rest-frame distance
from the corner <= BAND_M; the hand corners are not controlled by the robots):
  weft / warp: largest edge stretch along each grid direction, length/rest - 1 (positive = stretched)
  shear: largest |cosine| between the two edge directions at a vertex (0 = square), as capsule_cbf/strain.py
The estimate is 8 x 8 over the sheet (12 cm cells; ~mm depth noise -> a few % edge-strain noise), the twin 29 x 29.
Rest lengths: the estimate's uniform grid (estimator.yaml width/height); the twin's uv (0..1) x twin.yaml sheet size.

Usage (CPU, read only): python3 strain_limit.py <run_dir> [...]   prints per-run and pooled percentiles.
"""
import sys
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO/'scripts/hw'))
from twin_audit import deadman_intervals  # noqa: E402

STORE = Path('/home/taha/fabric_hw_data')
BAND_M = .18      # 1.5 estimate cells: the corner cell and its neighbours
ROBOT_CORNERS = (0, 1)   # twin/estimate corner order [0, columns-1, (rows-1)*columns, last]; robots first (cbf tension_corners)


def grid_strain(points, rest, rows, cols, corner_ids):
    """points (F, rows*cols, 3), rest (rows*cols, 2|3): per frame and corner the band maxima (weft, warp, shear)."""
    P = points.reshape(len(points), rows, cols, 3)
    R = np.asarray(rest, float).reshape(rows, cols, -1)
    ew, ew0 = P[:, :, 1:]-P[:, :, :-1], np.linalg.norm(R[:, 1:]-R[:, :-1], axis=-1)       # along a row
    ev, ev0 = P[:, 1:]-P[:, :-1], np.linalg.norm(R[1:]-R[:-1], axis=-1)                    # along a column
    sw = np.linalg.norm(ew, axis=-1)/ew0-1.
    sv = np.linalg.norm(ev, axis=-1)/ev0-1.
    a, b = ew[:, :-1, :], ev[:, :, :-1]                                                    # edges at vertex (i, j)
    cos = np.abs((a*b).sum(-1))/(np.linalg.norm(a, axis=-1)*np.linalg.norm(b, axis=-1)+1e-12)
    flat = R.reshape(-1, R.shape[-1])
    out = []
    for c in corner_ids:
        d = np.linalg.norm(R-flat[c], axis=-1)
        mw = (d[:, 1:] <= BAND_M) & (d[:, :-1] <= BAND_M)
        mv = (d[1:] <= BAND_M) & (d[:-1] <= BAND_M)
        mc = d[:-1, :-1] <= BAND_M
        out.append(np.stack((sw[:, mw].max(1), sv[:, mv].max(1), cos[:, mc].max(1)), axis=1))
    return np.stack(out, axis=1)   # (F, corners, 3)


def inside(t, intervals):
    return np.any([(t >= a) & (t <= b) for a, b in intervals], axis=0) if intervals else np.zeros(len(t), bool)


def run_strain(run):
    data = STORE/f'{run.parent.name}_{run.name}'
    intervals = [(a, b) for a, b in deadman_intervals(run) if np.isfinite(b)]
    est_cfg = yaml.safe_load((run/'cell/estimator.yaml').read_text())
    sheet = next(v for v in est_cfg.values() if isinstance(v, dict) and 'rows' in v and 'width_m' in v)
    rows, cols = sheet['rows'], sheet['columns']
    out = {}
    e = np.load(data/'estimate.npz')
    keep = inside(e['times_ns']/1e9, intervals) & ~e['degraded'].astype(bool)
    u, v = np.meshgrid(np.linspace(0, sheet['width_m'], cols), np.linspace(0, sheet['height_m'], rows))
    rest = np.stack((u, v), -1).reshape(-1, 2)
    corners = [0, cols-1, (rows-1)*cols, rows*cols-1]
    out['estimate'] = grid_strain(e['positions'][keep], rest, rows, cols, [corners[c] for c in ROBOT_CORNERS])
    t = np.load(data/'twin.npz')
    keep = inside(t['times_ns']/1e9, intervals)
    n = int(round(np.sqrt(t['positions'].shape[1])))
    tc = [0, n-1, (n-1)*n, n*n-1]
    twin_sheet = yaml.safe_load((run/'cell/twin.yaml').read_text())['sheet']
    rest = t['uv']*[twin_sheet['width_m'], twin_sheet['height_m']]     # uv spans 0..1
    out['twin'] = grid_strain(t['positions'][keep], rest, n, n, [tc[c] for c in ROBOT_CORNERS])
    return out


def describe(name, a):
    q = np.percentile(a.reshape(-1, 3), [50, 95, 99], axis=0)
    return (f'{name:9s} n={len(a):5d}  weft p50/p95/p99 {100*q[0, 0]:5.1f}/{100*q[1, 0]:5.1f}/{100*q[2, 0]:5.1f} %  '
            f'warp {100*q[0, 1]:5.1f}/{100*q[1, 1]:5.1f}/{100*q[2, 1]:5.1f} %  '
            f'|shear cos| {q[0, 2]:.3f}/{q[1, 2]:.3f}/{q[2, 2]:.3f}')


def main():
    pooled = {'estimate': [], 'twin': []}
    for arg in sys.argv[1:]:
        run = Path(arg).resolve()
        cond = (run/'condition.txt').read_text().replace('\n', ' ') if (run/'condition.txt').exists() else ''
        print(f'== {run.name}  {" ".join(w for w in cond.split() if w.startswith(("FORCE=", "GUARD=", "CBF=")))}')
        for kind, a in run_strain(run).items():
            print('   ' + describe(kind, a))
            pooled[kind].append(a)
    print('== pooled (robot-grip bands, both robots, motion only)')
    for kind, parts in pooled.items():
        if parts:
            print('   ' + describe(kind, np.concatenate(parts)))


if __name__ == '__main__':
    main()
