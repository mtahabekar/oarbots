#!/usr/bin/env python3
"""Nudging on / off on the November hardware data (docs/fabric_hardware2_prep.md section 4). GPU, read only.

    fabric_run.sh paper nudge replay [--runs live_190001 ...] [--workers 2]
    fabric_run.sh paper nudge report

Each closed-loop run's commanded window is replayed (as A7: from the live twin's recorded state at the window start,
the run's own sheet and obstacle, on the recorded grips) three ways:
  free     no correction (nudging OFF)
  legacy   the November nudging as it ran (the run's own feedback section: whole sheet, stiffness 40, damping 12, no
           uncertainty weighting; the integral up to 5 m/s^2)
  gated    the 2026-12-06 nudging (fabric_twin.feedback mode gated: no force within 12 cm of any edge (6 cm cosine
           ramp), normal-only, weight = OI gain sigma_t^2/(sigma_t^2+sigma_e^2) x observed-and-fresh x confident
           (sigma <= 3 cm) x Huber, gross errors (> 5 sigma) dropped, stiffness 4, damping 4, integral 10 (<= 0.5 m/s^2))
           with the cell's current gated settings (experiments/hardware/cell/twin.yaml).
  gated_k25 the same gating with the legacy-strength gain (stiffness 25 s^-2, damping 10 s^-1 (critical), accel cap 5
           m/s^2): separates what the gating does from what the weaker gain does.
The recorded estimates are applied as the live node applied them (at twin time max(measurement, received - delay),
against the twin state at the measurement). `degraded` is NOT passed to the gated nudger: in November every estimate
was flagged degraded only because of the estimator's > 100 ms latency rule, removed on 2026-12-06 (this replays what
the fixed estimator would have published).

Scored on every depth frame (nuc + Blue wrist, the cameras the estimator used) and on Silver's wrist camera where it
was up (never used by the estimator or the twin: withheld):
  - signed depth residual along the sheet normal per REGION of the nearest twin particle: edge band (< 12 cm from a
    sheet edge in material coordinates) and interior; RMS (tanh 5 cm), median (bias) and p95 |r|
  - edge kinking: mean |q[i-1] - 2 q[i] + q[i+1]| along the four boundary polylines (mm; the "twisted edge" of the
    November recordings shows as kinks the free twin does not have)
  - edge strain: p95 |segment length / rest length - 1| on the boundary
  - weights: per gated update the used / observed / confident vertex counts and gross errors
Per run JSON in WORK/nudge; report -> results/paper/hw2/nudge.json and nudge_runs.csv with paired differences
(variant - free) and Wilcoxon over runs.
"""
import argparse
import csv
import dataclasses
import json
import os
import sys
import time
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402

OUT = catalog.RESULTS / 'hw2'
WORK = catalog.WORK / 'nudge'
POINTS = 256
EDGE_M = .12
VARIANTS = ('free', 'legacy', 'gated', 'gated_k25')


def stats(r):
    r = np.asarray(r, float)
    r = r[np.isfinite(r)]
    if len(r) < 20:
        return None
    return dict(points=int(len(r)), median_mm=float(np.median(r)*1e3), p95_abs_mm=float(np.percentile(np.abs(r), 95)*1e3),
                rms_tanh50_mm=float(np.sqrt(np.mean((.05*np.tanh(r/.05))**2))*1e3))


def residuals(q, grid, points, gate_m=.15):
    """identify.signed_residuals, also returning the nearest particle of each point."""
    from scipy.spatial import cKDTree
    surface = q[grid]
    normal = np.cross(np.gradient(surface, axis=1), np.gradient(surface, axis=0))
    normal /= np.maximum(np.linalg.norm(normal, axis=2, keepdims=True), 1e-12)
    flat, normals = surface.reshape(-1, 3), normal.reshape(-1, 3)
    if normals[:, 2].mean() < 0:
        normals = -normals
    distance, index = cKDTree(flat).query(points)
    r = np.einsum('ij,ij->i', points-flat[index], normals[index])
    return np.where(distance <= gate_m, r, np.nan), grid.ravel()[index]


def edge_metrics(q, grid, rest):
    """(mean second difference along the boundary, mm; p95 boundary strain)."""
    loops = [grid[0], grid[-1], grid[:, 0], grid[:, -1]]
    kinks, strain = [], []
    for line in loops:
        p, r = q[line], rest[line]
        kinks.append(np.linalg.norm(p[:-2]-2*p[1:-1]+p[2:], axis=1))
        seg, seg0 = np.linalg.norm(np.diff(p, axis=0), axis=1), np.linalg.norm(np.diff(r, axis=0), axis=1)
        strain.append(np.abs(seg/np.maximum(seg0, 1e-9)-1))
    return float(np.mean(np.concatenate(kinks))*1e3), float(np.percentile(np.concatenate(strain), 95))


def replay_one(rid):
    os.environ.setdefault('WARP_CACHE_PATH', '/tmp/oarbots-fabric-audit-gpu')
    for p in ('src/fabric_twin', 'scripts/hw', 'src/human_hand_tracking'):
        sys.path.insert(0, str(catalog.REPO / p))
    from fabric_twin.cloth import TwinCloth
    from fabric_twin.feedback import Nudger
    from fabric_twin.node import load_twin_config
    from prediction_eval import obstacle_for
    import a1_contact
    run = catalog.BY_ID[rid]
    out_path = WORK / f"{rid.replace('/', '_')}.json"
    if out_path.exists():
        return rid
    started = time.time()
    loaded = load_twin_config(run.folder / 'cell/twin.yaml')
    spec, legacy_fb = obstacle_for(run.folder, loaded[0]), loaded[1]
    gated_fb = load_twin_config(catalog.REPO / 'experiments/hardware/cell/twin.yaml')[1]
    assert legacy_fb.mode == 'legacy' and gated_fb.mode == 'gated'
    delay_ns = int(hwdata.delay_sec(run)*1e9)
    tw = hwdata.twin(run)
    t_ns, pos, vel = tw['times_ns'], tw['positions'], tw['velocities']
    c_ns, corners = tw['corners_ns'], tw['corners'].astype(float)
    dep = np.load(hwdata.data_file(run, 'twin.depth.npz'))
    d_ns, offs, allp = dep['stamps_ns'], np.r_[0, np.cumsum(dep['counts'])], dep['points']
    est = np.load(hwdata.data_file(run, 'estimate.npz'))
    use = ~est['predicted']
    e_meas, e_recv = est['measurement_ns'][use], est['received_ns'][use]
    e_q, e_v, e_cov = est['positions'][use].astype(float), est['velocities'][use].astype(float), est['covariance'][use].astype(float)
    e_vis, e_age = est['visibility'][use].astype(float), est['observation_age_sec'][use].astype(float)
    rows_ = cols_ = int(round(np.sqrt(e_q.shape[1])))
    apply_all = np.maximum(e_meas, e_recv-delay_ns)
    order = np.argsort(apply_all, kind='stable')
    apply_at = apply_all[order]
    silver = a1_contact.silver_depth(run) if (run.data / 'bag/bag_0.mcap').exists() else None
    iv = hwdata.deadman_intervals(run)
    w0, w1 = int(iv[0][0]*1e9), int(iv[-1][1]*1e9)
    frames = np.flatnonzero((c_ns >= w0) & (c_ns <= w1))
    i0 = int(np.argmin(np.abs(t_ns-c_ns[frames[0]])))
    cloths = {m: TwinCloth(spec, corners[frames[0]]) for m in VARIANTS}
    for cl in cloths.values():
        cl.targets = cl.to_twin(corners[frames[0]])
        cl.set_state(pos[i0].astype(float), vel[i0].astype(float))
        cl.set_external(np.zeros((cl.count, 3)))
    ref = cloths['free']
    grid = np.lexsort((ref.uv[:, 0], ref.uv[:, 1])).reshape(spec.cells_y+1, spec.cells_x+1)
    uvm = ref.uv*[spec.width_m, spec.height_m]
    edge_distance = np.minimum.reduce([uvm[:, 0], spec.width_m-uvm[:, 0], uvm[:, 1], spec.height_m-uvm[:, 1]])
    is_edge = edge_distance < EDGE_M
    rest = ref.rest
    strong_fb = dataclasses.replace(gated_fb, stiffness_per_s2=25., damping_per_s=10., accel_limit_mps2=5.)
    nudgers = dict(legacy=Nudger(cloths['legacy'], rows_, cols_, legacy_fb), gated=Nudger(cloths['gated'], rows_, cols_, gated_fb),
                   gated_k25=Nudger(cloths['gated_k25'], rows_, cols_, strong_fb))
    histories = {m: deque(maxlen=120) for m in nudgers}
    k_est, last_meas = int(np.searchsorted(apply_at, c_ns[frames[0]], side='right')), None
    replaced = {m: 0 for m in nudgers}
    force_edge = {m: [] for m in nudgers}
    force_interior = {m: [] for m in nudgers}
    gated_info = []
    dsel = np.flatnonzero((d_ns >= c_ns[frames[0]]) & (d_ns <= c_ns[frames[-1]]))
    by_frame = {}
    for d, j in zip(dsel, np.searchsorted(c_ns, d_ns[dsel])):
        if j < len(c_ns) and abs(int(c_ns[j])-int(d_ns[d])) <= 50e6:
            by_frame.setdefault(int(j), []).append(int(d))
    sil = {}
    if silver is not None and len(silver['t']):
        s_ns = (silver['t']*1e9).astype(np.int64)
        ssel = np.flatnonzero((s_ns >= c_ns[frames[0]]) & (s_ns <= c_ns[frames[-1]]))
        for s, j in zip(ssel, np.searchsorted(c_ns, s_ns[ssel])):
            if j < len(c_ns) and abs(int(c_ns[j])-int(s_ns[s])) <= 50e6:
                sil.setdefault(int(j), []).append(int(s))
    res = {m: dict(edge=[], interior=[], silver_edge=[], silver_interior=[]) for m in VARIANTS}
    kinks = {m: [] for m in VARIANTS}
    strain = {m: [] for m in VARIANTS}
    rng = np.random.default_rng(0)
    for n_frame, j in enumerate(frames):
        for m, cl in cloths.items():
            cl.step(corners[j])
            if m in histories:
                q, v = cl.state()
                histories[m].append((int(c_ns[j]), q, v))
        while k_est < len(order) and apply_at[k_est] <= c_ns[j]:
            e = order[k_est]
            k_est += 1
            stamp = int(e_meas[e])
            if last_meas is not None and stamp <= last_meas:
                continue
            dt = 1/15 if last_meas is None else min(.5, max(1e-3, (stamp-last_meas)/1e9))
            last_meas = stamp
            for m, nudger in nudgers.items():
                if not histories[m]:      # just re-placed after a divergence: no state at this measurement yet
                    continue
                h = min(histories[m], key=lambda x: abs(x[0]-stamp))
                if abs(h[0]-stamp) > 1.5e9*spec.frame_dt:
                    continue
                if m.startswith('gated'):
                    force, info = nudger.force(h[1], h[2], e_q[e], e_v[e], e_cov[e].reshape(-1, 6, 6), e_vis[e], dt,
                                               observation_age=e_age[e])
                    if m == 'gated':
                        gated_info.append([info.get(k, np.nan) for k in ('used', 'observed', 'confident', 'gross_errors')])
                else:
                    force, info = nudger.force(h[1], h[2], e_q[e], e_v[e], e_cov[e].reshape(-1, 6, 6), e_vis[e], dt)
                if info.get('diverged'):
                    cl = cloths[m]
                    cl.place_from_mesh(e_q[e], rows_, cols_, cl.to_world(cl.targets), e_v[e])
                    nudger.reset(); cl.set_external(np.zeros((cl.count, 3))); histories[m].clear()
                    replaced[m] += 1
                    continue
                cloths[m].set_external(force)
                a = np.linalg.norm(np.asarray(force, float), axis=1)/np.maximum(cloths[m].mass, 1e-12)
                force_edge[m].append(float(a[is_edge].mean())); force_interior[m].append(float(a[~is_edge].mean()))
        if not (j in by_frame or j in sil or n_frame % 15 == 0):
            continue
        qs = {m: cl.state()[0] for m, cl in cloths.items()}
        if n_frame % 15 == 0:
            for m, q in qs.items():
                kk, ss = edge_metrics(q, grid, rest)   # lengths: the twin frame is orthogonal
                kinks[m].append(kk); strain[m].append(ss)
        for d in by_frame.get(j, []):
            p = allp[offs[d]:offs[d+1]].astype(float)
            if len(p) < 20:
                continue
            if len(p) > POINTS:
                p = p[rng.choice(len(p), POINTS, replace=False)]
            for m, q in qs.items():
                r, idx = residuals(q, grid, p)
                res[m]['edge'].append(r[is_edge[idx]]); res[m]['interior'].append(r[~is_edge[idx]])
        for s in sil.get(j, []):
            p = silver['points'][silver['offsets'][s]:silver['offsets'][s+1]].astype(float)
            if len(p) < 20:
                continue
            if len(p) > POINTS:
                p = p[rng.choice(len(p), POINTS, replace=False)]
            for m, q in qs.items():
                r, idx = residuals(q, grid, p)
                res[m]['silver_edge'].append(r[is_edge[idx]]); res[m]['silver_interior'].append(r[~is_edge[idx]])
    out = dict(run=rid, name=run.name, label=run.label, frames=int(len(frames)), replaced=replaced,
               seconds=round(time.time()-started, 1))
    for m in VARIANTS:
        out[m] = {k: stats(np.concatenate(v)) if v else None for k, v in res[m].items()}
        out[m]['all'] = stats(np.concatenate(res[m]['edge']+res[m]['interior'])) if res[m]['edge'] else None
        out[m]['edge_kink_mm'] = float(np.mean(kinks[m])) if kinks[m] else None
        out[m]['edge_strain_p95'] = float(np.mean(strain[m])) if strain[m] else None
        if m in nudgers:
            out[m]['accel_edge_mps2'] = float(np.mean(force_edge[m])) if force_edge[m] else None
            out[m]['accel_interior_mps2'] = float(np.mean(force_interior[m])) if force_interior[m] else None
    if gated_info:
        g = np.array(gated_info, float)
        out['gated_weights'] = dict(updates=int(len(g)), **{k: float(np.nanmedian(g[:, i])) for i, k in
                                                             enumerate(('used_median', 'observed_median', 'confident_median', 'gross_median'))},
                                    updates_with_none_used=int((g[:, 0] == 0).sum()))
    WORK.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(out, indent=1, default=float))
    f = lambda m, k: (out[m].get(k) or {}).get('rms_tanh50_mm', np.nan)  # noqa: E731
    print(f"{run.name} {run.label}: interior RMS free {f('free', 'interior'):.1f} legacy {f('legacy', 'interior'):.1f} "
          f"gated {f('gated', 'interior'):.1f} k25 {f('gated_k25', 'interior'):.1f} | edge {f('free', 'edge'):.1f} {f('legacy', 'edge'):.1f} {f('gated', 'edge'):.1f} mm | "
          f"kink {out['free']['edge_kink_mm']:.2f} {out['legacy']['edge_kink_mm']:.2f} {out['gated']['edge_kink_mm']:.2f} mm "
          f"({out['seconds']} s)", flush=True)
    return rid


def replay(a):
    WORK.mkdir(parents=True, exist_ok=True)
    runs = catalog.closed_loop()
    if a.runs:
        runs = [r for r in runs if any(x in r.id for x in a.runs)]
    if a.workers <= 1:
        for r in runs:
            replay_one(r.id)
    else:
        with ProcessPoolExecutor(a.workers) as pool:
            list(pool.map(replay_one, [r.id for r in runs]))


def report(a):
    from scipy.stats import wilcoxon
    rows = [json.loads(p.read_text()) for p in sorted(WORK.glob('*.json'))]
    if not rows:
        sys.exit(f'no replays in {WORK}: fabric_run.sh paper nudge replay')
    table = []
    for r in rows:
        row = dict(run=r['run'], name=r['name'], label=r['label'], frames=r['frames'])
        for m in VARIANTS:
            for region in ('all', 'interior', 'edge', 'silver_interior', 'silver_edge'):
                s = r[m].get(region) or {}
                row[f'{m}_{region}_rms_mm'] = s.get('rms_tanh50_mm', np.nan)
                row[f'{m}_{region}_median_mm'] = s.get('median_mm', np.nan)
            row[f'{m}_edge_kink_mm'] = r[m]['edge_kink_mm']
            row[f'{m}_edge_strain_p95'] = r[m]['edge_strain_p95']
        for m in VARIANTS[1:]:
            row[f'{m}_replaced'] = r['replaced'][m]
        table.append(row)
    OUT.mkdir(parents=True, exist_ok=True)
    with open(OUT / 'nudge_runs.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(table[0])); w.writeheader(); w.writerows(table)
    summary = dict(runs=len(table))
    for m in VARIANTS[1:]:
        for metric in ('all_rms_mm', 'interior_rms_mm', 'edge_rms_mm', 'silver_interior_rms_mm', 'silver_edge_rms_mm',
                       'edge_kink_mm', 'edge_strain_p95'):
            x = np.array([t[f'{m}_{metric}'] for t in table], float)
            y = np.array([t[f'free_{metric}'] for t in table], float)
            ok = np.isfinite(x) & np.isfinite(y)
            if ok.sum() < 5:
                continue
            d = x[ok]-y[ok]
            summary[f'{m}_minus_free_{metric}'] = dict(n=int(ok.sum()), median=float(np.median(d)),
                                                       iqr=np.percentile(d, [25, 75]).round(3).tolist(),
                                                       better_runs=int((d < 0).sum()), p=float(wilcoxon(d).pvalue))
        for metric in ('interior_rms_mm', 'edge_rms_mm', 'edge_kink_mm'):
            summary[f'{m}_{metric}_median'] = float(np.nanmedian([t[f'{m}_{metric}'] for t in table]))
    summary['free_interior_rms_mm_median'] = float(np.nanmedian([t['free_interior_rms_mm'] for t in table]))
    summary['free_edge_rms_mm_median'] = float(np.nanmedian([t['free_edge_rms_mm'] for t in table]))
    summary['free_edge_kink_mm_median'] = float(np.nanmedian([t['free_edge_kink_mm'] for t in table]))
    g = [r['gated_weights'] for r in rows if 'gated_weights' in r]
    if g:
        summary['gated_weights'] = {k: float(np.median([x[k] for x in g])) for k in g[0]}
    (OUT / 'nudge.json').write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['replay', 'report'])
    ap.add_argument('--runs', nargs='*')
    ap.add_argument('--workers', type=int, default=1)
    a = ap.parse_args()
    replay(a) if a.step == 'replay' else report(a)


if __name__ == '__main__':
    main()
