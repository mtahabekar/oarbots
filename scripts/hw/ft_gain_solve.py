#!/usr/bin/env python3
"""Force correction of a wrist F/T sensor from two calibration runs at the same poses, one with a known mass fixed
to the gripper.

    python3 scripts/hw/ft_gain_solve.py <robot> <base.samples.json> <loaded.samples.json> --mass 0.933 [--write]

Both runs are `fabric_run.sh ft calibrate` on the same pose file (`ft_cal_<robot>_<time>.samples.json`). Per pose, the
difference of the mean raw force (mapped to the measurement frame as the compensation does) is the load's weight
in the sensor frame, m * g. The tool, its cables and the sensor bias are the same in both runs, so they cancel
(cable forces only as far as the poses repeat). Solved by least squares:

  - K (3x3):   m g = K d          the force correction applied to the measured force
  - diag(K):   the per-axis scale, if the off-diagonal terms are small

Reported: K, its singular values, the per-pose error before and after, the gravity mismatch between the two runs
(pose repeatability). --write saves <loaded>.gain.json with K; the compensation does not read it until it is wired in.
"""
import argparse
import json
from pathlib import Path

import numpy as np

MAP = np.array([-1., 1., -1.])   # raw -> measurement axes, both robots (compensation.hpp)


def load(path):
    s = json.loads(Path(path).read_text())
    return np.array([d['gravity'] for d in s]), np.array([d['raw_mean'][:3] for d in s]) * MAP


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('robot')
    ap.add_argument('base')
    ap.add_argument('loaded')
    ap.add_argument('--mass', type=float, required=True)
    ap.add_argument('--max-error', type=float, default=2.0,
                    help='drop poses whose error with the full K exceeds this (N) and fit again (cables shifting under the load)')
    ap.add_argument('--write', action='store_true')
    a = ap.parse_args()
    g0, f0 = load(a.base)
    g1, f1 = load(a.loaded)
    if len(g0) != len(g1):
        raise SystemExit(f'pose counts differ: {len(g0)} vs {len(g1)}')
    mismatch = np.degrees(np.arccos(np.clip(np.sum(g0 * g1, 1) / np.linalg.norm(g0, axis=1) / np.linalg.norm(g1, axis=1), -1, 1)))
    d = f1 - f0                          # measured change, sensor frame
    w = a.mass * (g0 + g1) / 2           # the load's weight, sensor frame
    K = np.linalg.lstsq(d, w, rcond=None)[0].T          # w ~ K d
    first = np.linalg.norm(d @ K.T - w, axis=1)
    keep = first <= a.max_error
    if not keep.all():
        print(f'  dropped poses {[int(i) + 1 for i in np.flatnonzero(~keep)]} (error > {a.max_error} N with all poses: '
              f'{np.round(first[~keep], 2).tolist()})')
    d, w = d[keep], w[keep]
    K = np.linalg.lstsq(d, w, rcond=None)[0].T
    rng = np.random.default_rng(0)
    boot = np.array([np.diag(np.linalg.lstsq(d[i], w[i], rcond=None)[0].T)
                     for i in (rng.integers(0, len(d), len(d)) for _ in range(2000))])
    sd = boot.std(0)
    Kd = np.diag(np.sum(d * w, 0) / np.sum(d * d, 0))   # per-axis only
    err0 = np.linalg.norm(d - w, axis=1)
    errK = np.linalg.norm(d @ K.T - w, axis=1)
    errD = np.linalg.norm(d @ Kd.T - w, axis=1)
    scale = np.linalg.norm(d, axis=1) / np.linalg.norm(w, axis=1)
    print(f'{a.robot}: {len(g0)} poses, load {a.mass} kg ({a.mass*9.80665:.2f} N); pose repeatability: gravity differs '
          f'by median {np.median(mismatch):.2f} deg, max {mismatch.max():.2f} deg')
    print(f'  measured/true size per pose: median {np.median(scale):.3f}, range {scale.min():.3f}-{scale.max():.3f}')
    print('  K (true = K measured):')
    for row in K:
        print('    ' + '  '.join(f'{v:+.3f}' for v in row))
    print(f'  diagonal {np.round(np.diag(K), 3)} +- {np.round(sd, 3)} (bootstrap sd over poses)')
    print(f'  singular values {np.round(np.linalg.svd(K, compute_uv=False), 3)}; per-axis only: {np.round(np.diag(Kd), 3)}')
    print(f'  error per pose (N): none median {np.median(err0):.2f} max {err0.max():.2f} | per-axis median {np.median(errD):.2f} '
          f'max {errD.max():.2f} | full K median {np.median(errK):.2f} max {errK.max():.2f}')
    if a.write:
        out = Path(a.loaded).with_suffix('.gain.json')
        out.write_text(json.dumps({'robot': a.robot, 'mass_kg': a.mass, 'base': Path(a.base).name, 'loaded': Path(a.loaded).name,
                                   'K': K.round(5).tolist(), 'K_per_axis': np.diag(Kd).round(5).tolist(),
                                   'K_diag_sd': sd.round(4).tolist(), 'poses_used': int(keep.sum()),
                                   'dropped_poses': [int(i) + 1 for i in np.flatnonzero(~keep)],
                                   'error_n': {'none': float(np.median(err0)), 'per_axis': float(np.median(errD)),
                                               'full': float(np.median(errK))}}, indent=1))
        print(f'  wrote {out}')


if __name__ == '__main__':
    main()
