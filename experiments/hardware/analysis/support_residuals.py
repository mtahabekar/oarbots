#!/usr/bin/env python3
"""Twin - depth residual on a common, ungated point support (audit of 25 Nov, P0). `fabric_run.sh paper support run`.

M3 (procedure §6.1) is the signed distance of each depth point to the nearest twin *particle*, along that particle's
normal, keeping only points within 0.15 m of it (GATE_M). The audit asked whether that gate (which drops the worst
points, differently for each twin) and the nearest-vertex approximation change the results. Here every closed-loop
run's live twin (twin.npz, the state the CBF used) is scored, on its commanded window, against every recorded sheet
depth point (twin.depth.npz: the perception's sheet segmentation, selected independently of any twin) three ways:

  gated_vertex     the current M3: nearest particle, along its normal, |distance to particle| < 0.15 m
  ungated_vertex   the same, no gate
  ungated_triangle exact distance to the twin's triangle mesh (two triangles per cell), signed by the triangle's upward
                   normal; candidates are the triangles around the 3 nearest particles

Per run and camera: points, the share the gate rejects, median signed, mean and p95 of |r|, RMS, robust RMS
(5 cm tanh, as elsewhere); the nearest-vertex approximation error (|vertex residual| - triangle distance) on gated points.
Every 2nd window frame, at most 256 points per frame (seeded). Then the A3 gap correlation (M4 run median against the
residual run median) with each definition, and the gate's retention per replay hypothesis from a4/paired_replay.csv
(the replays kept no states, so re-scoring them on common points needs a GPU replay).

Outputs results/paper/support/: run_support.csv, support.json.
"""
import argparse
import csv
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'support'
EVERY, MAX_POINTS, K_VERT = 2, 256, 3


def triangles(n):
    """(T, 3) vertex indices of a row-major n x n grid, two triangles per cell; incident triangles per vertex (V, 6)."""
    i, j = np.meshgrid(np.arange(n - 1), np.arange(n - 1), indexing='ij')
    a, b, c, d = i * n + j, i * n + j + 1, (i + 1) * n + j, (i + 1) * n + j + 1
    tri = np.concatenate([np.stack([a, b, c], -1).reshape(-1, 3), np.stack([c, b, d], -1).reshape(-1, 3)])
    inc = [[] for _ in range(n * n)]
    for t, vs in enumerate(tri):
        for v in vs:
            inc[v].append(t)
    width = max(len(x) for x in inc)
    return tri, np.array([x + [-1] * (width - len(x)) for x in inc])


def closest_on_triangles(p, A, B, C):
    """Closest points on triangles (A, B, C) to points p, all (N, 3) (Ericson, Real-Time Collision Detection 5.1.5)."""
    ab, ac, ap = B - A, C - A, p - A
    d1, d2 = (ab * ap).sum(-1), (ac * ap).sum(-1)
    bp = p - B
    d3, d4 = (ab * bp).sum(-1), (ac * bp).sum(-1)
    cp = p - C
    d5, d6 = (ab * cp).sum(-1), (ac * cp).sum(-1)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    with np.errstate(divide='ignore', invalid='ignore'):
        denom = 1. / (va + vb + vc)
        v, w = vb * denom, vc * denom
        out = A + ab * v[:, None] + ac * w[:, None]                                   # interior
        t_ab = d1 / (d1 - d3)
        t_ac = d2 / (d2 - d6)
        t_bc = (d4 - d3) / ((d4 - d3) + (d5 - d6))
    cases = [((d1 <= 0) & (d2 <= 0), A),
             ((d3 >= 0) & (d4 <= d3), B),
             ((d6 >= 0) & (d5 <= d6), C),
             ((vc <= 0) & (d1 >= 0) & (d3 <= 0), A + ab * t_ab[:, None]),
             ((vb <= 0) & (d2 >= 0) & (d6 <= 0), A + ac * t_ac[:, None]),
             ((va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0), B + (C - B) * t_bc[:, None])]
    done = np.zeros(len(p), bool)
    for m, q in cases:                     # the first matching region wins, as in the reference algorithm
        m = m & ~done
        out[m] = q[m]
        done |= m
    return out


def score_frame(q, tri, inc, pts):
    """Per point: gated flag, vertex residual (signed), triangle distance (signed)."""
    flat, normals = metrics.surface(q)
    flat = flat.astype(float)
    dist_v, idx = cKDTree(flat).query(pts, k=K_VERT)
    r_vertex = np.einsum('ij,ij->i', pts - flat[idx[:, 0]], normals[idx[:, 0]])
    gated = dist_v[:, 0] < metrics.GATE_M
    cand = inc[idx].reshape(len(pts), -1)                       # incident triangles of the k nearest vertices
    best = np.full(len(pts), np.inf)
    best_sign = np.ones(len(pts))
    for c in range(cand.shape[1]):
        t = cand[:, c]
        ok = t >= 0
        if not ok.any():
            continue
        A, B, C = (flat[tri[t[ok], k]] for k in range(3))
        cp = closest_on_triangles(pts[ok], A, B, C)
        d = np.linalg.norm(pts[ok] - cp, axis=1)
        nrm = np.cross(B - A, C - A)
        nrm *= np.where(nrm[:, 2:3] < 0, -1., 1.)
        s = np.sign(((pts[ok] - cp) * nrm).sum(-1))
        better = d < best[ok]
        sub = np.flatnonzero(ok)[better]
        best[sub], best_sign[sub] = d[better], np.where(s[better] == 0, 1., s[better])
    return gated, r_vertex, best * best_sign


def stats(r):
    r = r[np.isfinite(r)]
    if len(r) < 20:
        return {}
    a = np.abs(r)
    return dict(points=int(len(r)), median_mm=1e3 * float(np.median(r)), mean_abs_mm=1e3 * float(a.mean()),
                p95_abs_mm=1e3 * float(np.percentile(a, 95)), rms_mm=1e3 * float(np.sqrt((r ** 2).mean())),
                rms_tanh50_mm=1e3 * float(np.sqrt(np.mean((.05 * np.tanh(r / .05)) ** 2))))


def run_one(rid):
    run = catalog.BY_ID[rid]
    tw = hwdata.twin(run)
    times = tw['times_ns'] / 1e9
    positions = tw['positions']
    uv = tw['uv'].astype(float)
    n = int(round(np.sqrt(len(uv))))
    grid = np.lexsort((uv[:, 0], uv[:, 1])).reshape(n, n)
    tri, inc = triangles(n)
    dep = hwdata.depth(run)
    fr = metrics.frames(run)
    k_tw, ok_tw = metrics.nearest(times, dep['t'], .05)
    use = np.flatnonzero(fr['window'] & ok_tw & (dep['counts'] > 0))[::EVERY]
    acc = {cam: {'gated': [], 'vertex': [], 'tri': [], 'tri_all_gate': [], 'approx': []} for cam in ('all', 0, 1)}
    rng = np.random.default_rng(0)
    for j in use:
        pts = dep['points'][dep['offsets'][j]:dep['offsets'][j + 1]].astype(float)
        if len(pts) > MAX_POINTS:
            pts = pts[rng.choice(len(pts), MAX_POINTS, replace=False)]
        gated, rv, rt = score_frame(positions[k_tw[j]].astype(float)[grid], tri, inc, pts)
        for cam in ('all', int(dep['camera'][j])):
            a = acc[cam]
            a['gated'].append(np.where(gated, rv, np.nan))
            a['vertex'].append(rv)
            a['tri'].append(rt)
            a['approx'].append(np.where(gated, np.abs(rv) - np.abs(rt), np.nan))
    rows = []
    for cam, a in acc.items():
        if not a['vertex']:
            continue
        g, v, t, ap = (np.concatenate(a[k]) for k in ('gated', 'vertex', 'tri', 'approx'))
        row = dict(run=run.id, label=run.label, experiment=run.experiment, camera=cam, frames=len(use),
                   gate_rejected_share=float(np.isnan(g).mean()),
                   approx_median_mm=1e3 * float(np.nanmedian(ap)), approx_p95_mm=1e3 * float(np.nanpercentile(ap, 95)))
        for name, r in (('gated_vertex', g), ('ungated_vertex', v), ('ungated_triangle', t)):
            row.update({f'{name}_{k}': x for k, x in stats(r).items()})
        if cam == 'all':
            real, twin = fr['real_clear'][fr['window']], fr['twin_clear'][fr['window']]
            row['m4_median_cm'] = 100 * float(np.nanmedian(real - twin))
        rows.append(row)
    return rows


def run(a):
    runs = catalog.closed_loop()
    with ProcessPoolExecutor(a.workers) as pool:
        rows = [r for rr in pool.map(run_one, [r.id for r in runs]) for r in rr]
    write_csv(OUT / 'run_support.csv', rows)
    allr = [r for r in rows if r['camera'] == 'all']
    from a3_drift import corr_boot
    res = dict(runs=len(allr), points_per_run_median=float(np.median([r['ungated_triangle_points'] for r in allr])),
               gate_rejected_share=dict(median=float(np.median([r['gate_rejected_share'] for r in allr])),
                                        range=[float(min(r['gate_rejected_share'] for r in allr)),
                                               float(max(r['gate_rejected_share'] for r in allr))]),
               vertex_approximation_mm=dict(median_of_run_medians=float(np.median([r['approx_median_mm'] for r in allr])),
                                            median_of_run_p95=float(np.median([r['approx_p95_mm'] for r in allr]))))
    for name in ('gated_vertex', 'ungated_vertex', 'ungated_triangle'):
        res[name] = {k: float(np.median([r[f'{name}_{k}'] for r in allr]))
                     for k in ('median_mm', 'mean_abs_mm', 'p95_abs_mm', 'rms_mm', 'rms_tanh50_mm')}
        res[f'gap_vs_{name}_median'] = corr_boot([r[f'{name}_median_mm'] for r in allr], [r['m4_median_cm'] for r in allr])
    # paired run differences, ungated triangle minus gated vertex
    for k in ('median_mm', 'p95_abs_mm', 'rms_tanh50_mm'):
        d = np.array([r[f'ungated_triangle_{k}'] - r[f'gated_vertex_{k}'] for r in allr])
        res[f'ungated_minus_gated_{k}'] = dict(median=float(np.median(d)), range=[float(d.min()), float(d.max())])
    # gate retention by replay hypothesis (A4)
    rep = list(csv.DictReader(open(catalog.RESULTS / 'a4/paired_replay.csv')))
    keep = {}
    for r in rep:
        keep.setdefault(f"{r['experiment']} {r['distortion']} {r['hypothesis']}", []).append(float(r['near_sheet']))
    res['a4_gate_retention_by_hypothesis'] = {k: dict(n=len(v), median=float(np.median(v)), min=float(min(v)))
                                              for k, v in sorted(keep.items())}
    (OUT / 'support.json').write_text(json.dumps(res, indent=1))
    print(json.dumps({k: v for k, v in res.items() if k != 'a4_gate_retention_by_hypothesis'}, indent=1))
    write_provenance(OUT, step='support run', params=dict(every=EVERY, max_points=MAX_POINTS, k_vertices=K_VERT,
                     gate_m=metrics.GATE_M), runs=runs, inputs=[catalog.RESULTS / 'a4/paired_replay.csv'])


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['run', 'selftest'])
    ap.add_argument('--workers', type=int, default=5)
    a = ap.parse_args()
    if a.step == 'selftest':
        selftest()
    else:
        run(a)


def selftest():
    """Triangle distance against a brute-force reference on a random bumpy sheet."""
    rng = np.random.default_rng(1)
    n = 15
    x, y = np.meshgrid(np.linspace(0, .84, n), np.linspace(0, .84, n), indexing='ij')
    q = np.stack([x, y, .05 * np.sin(6 * x) * np.cos(5 * y)], -1)
    tri, inc = triangles(n)
    pts = np.c_[rng.uniform(-.05, .9, (300, 2)), rng.uniform(-.1, .15, 300)]
    _, rv, rt = score_frame(q, tri, inc, pts)
    flat = q.reshape(-1, 3)
    A, B, C = (flat[tri[:, k]] for k in range(3))
    brute = np.array([np.linalg.norm(p - closest_on_triangles(np.repeat(p[None], len(tri), 0), A, B, C), axis=1).min()
                      for p in pts])
    err = np.abs(np.abs(rt) - brute)
    print(f'triangle distance vs brute force: max error {1e3 * err.max():.3f} mm, '
          f'{(err > 1e-6).sum()} of {len(pts)} points differ')


if __name__ == '__main__':
    main()
