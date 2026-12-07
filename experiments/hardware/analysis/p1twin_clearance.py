#!/usr/bin/env python3
"""Paper 1, H2: which model knows the clearance to the obstacle (paper1/PLAN.md, 4 Dec 2026).
`fabric_run.sh paper p1twin run [--runs ..] [--workers N]` (GPU), then `paper p1twin report` (CPU).

run     The 23 E3/E4 carries (the reference identified cell). Each commanded window is replayed on the recorded grasps from the live
        twin state at its start, as A7, four ways: identified cell without nudging (fit_free) and with it (fit_corr, the nudging fed
        the recorded EnKF estimates exactly as the live node did), and the same cell with the nominal, pre-identification stretch
        3e4 (x24 of the identified 1230.9; nom_free, nom_corr). Also scored, without simulation: the recorded live twin and the
        recorded EnKF mean (8 x 8 vertices, bilinearly upsampled to the twin's grid). Per depth frame with >= 50 sheet points:
        real clearance = third-closest depth point to the obstacle reference surface (M4); model clearance = smallest distance of
        the model's particles to it; EnKF position sigma along the surface normal at the estimate vertex closest to the obstacle
        and at the vertex nearest the twin's closest particle.
report  Signed error e = model - real (positive: the model places the sheet farther from the obstacle than it is, the unsafe
        direction), over all frames and those with real clearance < 20 cm, pooled over frames with carry-bootstrap intervals;
        coverage of e <= gamma sigma (gamma 1, 2, 3).
Per carry npz in WORK/p1twin/run; report in results/paper/p1twin/.
"""
import argparse
import csv
import json
import os
import sys
import time
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'p1twin'
WORK = catalog.WORK / 'p1twin'
NOMINAL_STRETCH = (3.e4, 3.e4, 6.e3)
MODELS = ('live', 'fit_corr', 'fit_free', 'nom_corr', 'nom_free', 'enkf')
NEAR = .20
REPORT_MODELS = MODELS + ('enkf_causal', 'enkf_held_out')


def unit_normal(capsule, x, h=1e-3):
    g = np.array([(hwdata.capsule_distance(x[None] + h * e, capsule)[0] - hwdata.capsule_distance(x[None] - h * e, capsule)[0]) / (2 * h)
                  for e in np.eye(3)])
    return g / max(np.linalg.norm(g), 1e-12)


def replay_one(rid):
    os.environ.setdefault('WARP_CACHE_PATH', '/tmp/oarbots-fabric-audit-gpu')
    sys.path.insert(0, str(catalog.REPO / 'src/fabric_twin'))
    sys.path.insert(0, str(catalog.REPO / 'scripts/hw'))
    from scipy.ndimage import zoom
    from fabric_twin.cloth import TwinCloth
    from fabric_twin.feedback import Nudger
    from fabric_twin.node import load_twin_config
    from prediction_eval import obstacle_for
    run = catalog.BY_ID[rid]
    out_path = WORK / 'run' / f"{rid.replace('/', '_')}.npz"
    if out_path.exists():
        return rid
    t_start = time.time()
    loaded = load_twin_config(run.folder / 'cell/twin.yaml')
    spec, fb = obstacle_for(run.folder, loaded[0]), loaded[1]
    specs = dict(fit=spec, nom=replace(spec, stretch=NOMINAL_STRETCH))
    delay_ns = int(hwdata.delay_sec(run) * 1e9)
    tw = hwdata.twin(run)
    t_ns, pos, vel = tw['times_ns'], tw['positions'], tw['velocities']
    c_ns, corners = tw['corners_ns'], tw['corners'].astype(float)
    dep = np.load(hwdata.data_file(run, 'twin.depth.npz'))
    d_ns, offs, allp = dep['stamps_ns'], np.r_[0, np.cumsum(dep['counts'])], dep['points']
    est = np.load(hwdata.data_file(run, 'estimate.npz'))
    use = ~est['predicted']
    e_meas, e_recv = est['measurement_ns'][use], est['received_ns'][use]
    e_q, e_v, e_cov = est['positions'][use].astype(float), est['velocities'][use].astype(float), est['covariance'][use].astype(float)
    e_vis, e_deg = est['visibility'][use].astype(float), est['degraded'][use]
    n_side = int(round(np.sqrt(e_q.shape[1])))
    order = np.argsort(np.maximum(e_meas, e_recv - delay_ns), kind='stable')
    apply_at = np.maximum(e_meas, e_recv - delay_ns)[order]
    e_meas_sorted = e_meas[order]
    capsule = (hwdata.obstacle(run) or {}).get('capsule')
    iv = hwdata.deadman_intervals(run)
    w0, w1 = int(iv[0][0] * 1e9), int(iv[-1][1] * 1e9)
    frames = np.flatnonzero((c_ns >= w0) & (c_ns <= w1))
    i0 = int(np.argmin(np.abs(t_ns - c_ns[frames[0]])))
    cloths, nudgers, hist, state = {}, {}, {}, {}
    for name in ('fit_free', 'fit_corr', 'nom_free', 'nom_corr'):
        cl = TwinCloth(specs[name[:3]], corners[frames[0]])
        cl.targets = cl.to_twin(corners[frames[0]])
        cl.set_state(pos[i0].astype(float), vel[i0].astype(float))
        cl.set_external(np.zeros((cl.count, 3)))
        cloths[name] = cl
        if name.endswith('corr'):
            nudgers[name], hist[name], state[name] = Nudger(cl, n_side, n_side, fb), deque(maxlen=120), dict(last=None, replaced=0)
    k_est = int(np.searchsorted(apply_at, c_ns[frames[0]], side='right'))
    dsel = np.flatnonzero((d_ns >= c_ns[frames[0]]) & (d_ns <= c_ns[frames[-1]]))
    jd = np.searchsorted(c_ns, d_ns[dsel])
    by_frame = {}
    for d, j in zip(dsel, jd):
        if j < len(c_ns) and abs(int(c_ns[j]) - int(d_ns[d])) <= 50e6:
            by_frame.setdefault(int(j), []).append(int(d))
    rec = {k: [] for k in ('t', 'real', *MODELS, 'sigma_enkf', 'sigma_twin', 'est_age_ms')}
    for j in frames:
        g = corners[j]
        for cl in cloths.values():
            cl.step(g)
        for name in nudgers:
            q, v = cloths[name].state()
            hist[name].append((int(c_ns[j]), q, v))
        while k_est < len(order) and apply_at[k_est] <= c_ns[j]:
            e = order[k_est]
            k_est += 1
            stamp = int(e_meas[e])
            for name, nud in nudgers.items():
                st, cl = state[name], cloths[name]
                h = min(hist[name], key=lambda x: abs(x[0] - stamp))
                if abs(h[0] - stamp) > 1.5e9 * spec.frame_dt or (st['last'] is not None and stamp <= st['last']):
                    continue
                dt = 1 / 15 if st['last'] is None else min(.5, max(1e-3, (stamp - st['last']) / 1e9))
                st['last'] = stamp
                force, info = nud.force(h[1], h[2], e_q[e], e_v[e], e_cov[e].reshape(-1, 6, 6), e_vis[e], dt)
                if info.get('diverged') and not e_deg[e]:
                    cl.place_from_mesh(e_q[e], n_side, n_side, cl.to_world(cl.targets), e_v[e])
                    nud.reset()
                    cl.set_external(np.zeros((cl.count, 3)))
                    hist[name].clear()
                    st['replaced'] += 1
                    continue
                cl.set_external(force)
        if j not in by_frame or capsule is None:
            continue
        il = int(np.argmin(np.abs(t_ns - c_ns[j])))
        ql = pos[il].astype(float) if abs(int(t_ns[il]) - int(c_ns[j])) <= 20e6 else None
        ke = int(np.argmin(np.abs(e_meas_sorted - c_ns[j])))
        eok = abs(int(e_meas_sorted[ke]) - int(c_ns[j])) <= 100e6
        for d in by_frame[j]:
            p = allp[offs[d]:offs[d + 1]].astype(float)
            if len(p) < 50:
                continue
            row = dict(t=c_ns[j] / 1e9, real=float(np.sort(hwdata.capsule_distance(p, capsule))[2]))
            qs = {k: cloths[k].state()[0] for k in cloths}
            qs['live'] = ql
            for k in ('live', 'fit_corr', 'fit_free', 'nom_corr', 'nom_free'):
                row[k] = float(hwdata.capsule_distance(qs[k], capsule).min()) if qs[k] is not None else np.nan
            if eok:
                e = order[ke]
                eq = e_q[e].reshape(n_side, n_side, 3)
                fine = np.stack([zoom(eq[..., a], spec.cells_x / (n_side - 1) + 1e-9, order=1) for a in range(3)], -1).reshape(-1, 3)
                row['enkf'] = float(hwdata.capsule_distance(fine, capsule).min())
                dv = hwdata.capsule_distance(e_q[e], capsule)
                iv_ = int(np.argmin(dv))
                n = unit_normal(capsule, e_q[e][iv_])
                row['sigma_enkf'] = float(np.sqrt(max(n @ e_cov[e][iv_, :3, :3] @ n, 0.)))
                qref = qs['live'] if qs['live'] is not None else qs['fit_corr']
                ip = int(np.argmin(hwdata.capsule_distance(qref, capsule)))
                iv2 = int(np.argmin(np.linalg.norm(e_q[e] - qref[ip], axis=1)))
                n2 = unit_normal(capsule, qref[ip])
                row['sigma_twin'] = float(np.sqrt(max(n2 @ e_cov[e][iv2, :3, :3] @ n2, 0.)))
                row['est_age_ms'] = (int(c_ns[j]) - int(e_meas_sorted[ke])) / 1e6
            for k in rec:
                rec[k].append(row.get(k, np.nan))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out_path, **{k: np.asarray(v, float) for k, v in rec.items()},
                        replaced=np.array([state[k]['replaced'] for k in ('fit_corr', 'nom_corr')]))
    real = np.asarray(rec['real'])
    msg = ' '.join(f"{k} {100 * np.nanmedian(np.asarray(rec[k]) - real):+.1f}" for k in MODELS)
    print(f"{rid} {run.label}: {len(real)} frames, median error (cm) {msg} ({time.time() - t_start:.0f} s)", flush=True)
    return rid


def causal_enkf(rid, t):
    """EnKF clearance the filter could have used, at twin times t (s): 'causal' = the latest analysis received by wall time t + delay
    (when the twin state at t was computed); 'held_out' = the latest analysis measured more than 20 ms before t, so the depth frame
    being scored was not assimilated. Also the age of each estimate (ms)."""
    from scipy.ndimage import zoom
    run = catalog.BY_ID[rid]
    est = np.load(hwdata.data_file(run, 'estimate.npz'))
    use = ~est['predicted']
    meas, recv, q = est['measurement_ns'][use], est['received_ns'][use], est['positions'][use].astype(float)
    cov = est['covariance'][use]
    n_side = int(round(np.sqrt(q.shape[1])))
    capsule = (hwdata.obstacle(run) or {}).get('capsule')
    delay = int(hwdata.delay_sec(run) * 1e9)
    by_recv, by_meas = np.argsort(recv, kind='stable'), np.argsort(meas, kind='stable')
    out = {k: np.full(len(t), np.nan) for k in ('causal', 'held_out', 'causal_age_ms', 'held_out_age_ms', 'causal_sigma')}
    sig = {}

    def sigma(e):
        if e not in sig:
            iv_ = int(np.argmin(hwdata.capsule_distance(q[e], capsule)))
            n = unit_normal(capsule, q[e][iv_])
            sig[e] = float(np.sqrt(max(n @ cov[e][iv_, :3, :3] @ n, 0.)))
        return sig[e]
    cache = {}

    def clear(e):
        if e not in cache:
            eq = q[e].reshape(n_side, n_side, 3)
            fine = np.stack([zoom(eq[..., a], 28 / (n_side - 1) + 1e-9, order=1) for a in range(3)], -1).reshape(-1, 3)
            cache[e] = float(hwdata.capsule_distance(fine, capsule).min())
        return cache[e]
    for k, tt in enumerate(t):
        tn = int(tt * 1e9)
        i = np.searchsorted(recv[by_recv], tn + delay, side='right') - 1
        if i >= 0:
            e = by_recv[i]
            out['causal'][k], out['causal_age_ms'][k], out['causal_sigma'][k] = clear(e), (tn - int(meas[e])) / 1e6, sigma(e)
        i = np.searchsorted(meas[by_meas], tn - int(20e6), side='right') - 1
        if i >= 0:
            e = by_meas[i]
            out['held_out'][k], out['held_out_age_ms'][k] = clear(e), (tn - int(meas[e])) / 1e6
    return out


def runs_used():
    return [r for r in catalog.closed_loop() if r.experiment in ('E3', 'E4')]


def run(a):
    (WORK / 'run').mkdir(parents=True, exist_ok=True)
    runs = [r for r in runs_used() if not a.runs or any(x in r.id for x in a.runs)]
    if a.workers <= 1:
        for r in runs:
            replay_one(r.id)
    else:
        with ProcessPoolExecutor(a.workers) as pool:
            list(pool.map(replay_one, [r.id for r in runs]))
    if not a.runs:
        write_provenance(WORK / 'run', step='p1twin run', params=dict(nominal_stretch=NOMINAL_STRETCH), runs=runs)


def report(_a):
    OUT.mkdir(parents=True, exist_ok=True)
    data = {}
    for r in runs_used():
        p = WORK / 'run' / f"{r.id.replace('/', '_')}.npz"
        if p.exists():
            data[r.id] = dict(np.load(p))
            c = causal_enkf(r.id, data[r.id]['t'])
            data[r.id]['enkf_causal'], data[r.id]['enkf_held_out'] = c['causal'], c['held_out']
            data[r.id]['causal_age_ms'], data[r.id]['held_out_age_ms'] = c['causal_age_ms'], c['held_out_age_ms']
            data[r.id]['sigma_causal'] = c['causal_sigma']
    ids = sorted(data)
    rng = np.random.default_rng(0)
    out = dict(carries=len(ids), definition='e = model clearance - real clearance (depth, third-closest point); positive = unsafe')

    def stat(per):
        x = np.concatenate(per)
        x = x[np.isfinite(x)]
        b = []
        for _ in range(2000):
            y = np.concatenate([per[i] for i in rng.integers(0, len(per), len(per))])
            y = y[np.isfinite(y)]
            if len(y):
                b.append([np.median(y), np.median(np.abs(y)), np.percentile(y, 95)])
        b = np.array(b)
        return dict(frames=int(len(x)), median_cm=float(100 * np.median(x)), median_ci=[float(100 * v) for v in np.percentile(b[:, 0], [2.5, 97.5])],
                    median_abs_cm=float(100 * np.median(np.abs(x))), median_abs_ci=[float(100 * v) for v in np.percentile(b[:, 1], [2.5, 97.5])],
                    p95_cm=float(100 * np.percentile(x, 95)), p95_ci=[float(100 * v) for v in np.percentile(b[:, 2], [2.5, 97.5])],
                    over_desired=float(np.mean(x > .095)))
    rows = []
    for scope in ('all', 'near'):
        for m in REPORT_MODELS:
            per = []
            for i in ids:
                d = data[i]
                sel = np.isfinite(d['real']) & ((d['real'] < NEAR) if scope == 'near' else True)
                per.append((d[m] - d['real'])[sel])
            s = stat(per)
            out.setdefault(scope, {})[m] = s
            rows.append(dict(scope=scope, model=m, **{k: (v if not isinstance(v, list) else '/'.join(f'{x:.2f}' for x in v)) for k, v in s.items()}))
            print(f"{scope:4s} {m:9s} frames {s['frames']:6d}  median {s['median_cm']:+6.2f} cm  |e| {s['median_abs_cm']:5.2f}  p95 {s['p95_cm']:6.2f}"
                  f"  over 9.5 cm {100 * s['over_desired']:5.2f} %", flush=True)
    # paired per-carry medians (near frames): identified vs nominal, corrected vs free, twin vs EnKF
    pairs = (('fit_corr', 'fit_free'), ('fit_corr', 'nom_corr'), ('fit_free', 'nom_free'), ('live', 'enkf'), ('fit_corr', 'enkf'), ('live', 'enkf_causal'), ('live', 'enkf_held_out'), ('enkf_causal', 'enkf'))
    for a_, b_ in pairs:
        diffs = []
        for i in ids:
            d = data[i]
            sel = np.isfinite(d['real']) & (d['real'] < NEAR) & np.isfinite(d[a_]) & np.isfinite(d[b_])
            if sel.sum() >= 20:
                diffs.append(np.median(np.abs(d[a_][sel] - d['real'][sel])) - np.median(np.abs(d[b_][sel] - d['real'][sel])))
        diffs = np.array(diffs)
        out.setdefault('paired_abs_near', {})[f'{a_} - {b_}'] = dict(carries=len(diffs), median_cm=float(100 * np.median(diffs)),
                                                                   better=int((diffs < 0).sum()))
    out['estimate_age_ms'] = {k: float(np.nanmedian(np.concatenate([data[i][f'{k}_age_ms'] for i in ids]))) for k in ('causal', 'held_out')}
    # coverage of the uncertainty margin (near frames)
    for m, sg in (('enkf', 'sigma_enkf'), ('enkf_causal', 'sigma_causal'), ('live', 'sigma_twin'), ('fit_corr', 'sigma_twin')):
        e = np.concatenate([(data[i][m] - data[i]['real'])[data[i]['real'] < NEAR] for i in ids])
        s = np.concatenate([data[i][sg][data[i]['real'] < NEAR] for i in ids])
        ok = np.isfinite(e) & np.isfinite(s)
        out.setdefault('coverage_near', {})[m] = dict(frames=int(ok.sum()), sigma_median_cm=float(100 * np.median(s[ok])),
                                                      **{f'gamma_{g}': float(np.mean(e[ok] <= g * s[ok])) for g in (1, 2, 3)},
                                                      corr_abs_error_sigma=float(np.corrcoef(np.abs(e[ok]), s[ok])[0, 1]))
    near_arrays = {}
    for m in REPORT_MODELS:
        e = [(data[i][m] - data[i]['real'])[np.isfinite(data[i]['real']) & (data[i]['real'] < NEAR)] for i in ids]
        near_arrays[m] = np.concatenate(e)
        near_arrays[f'{m}_carry'] = np.concatenate([np.full(len(x), k) for k, x in enumerate(e)])
    np.savez_compressed(OUT / 'near_errors.npz', **near_arrays)
    with open(OUT / 'errors.csv', 'w', newline='') as fh:
        wr = csv.DictWriter(fh, list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)
    (OUT / 'summary.json').write_text(json.dumps(out, indent=1) + '\n')
    write_provenance(OUT, step='p1twin report', params=dict(near=NEAR), runs=[catalog.BY_ID[i] for i in ids])
    print(json.dumps({k: v for k, v in out.items() if k in ('paired_abs_near', 'coverage_near')}, indent=1))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('step', choices=('run', 'report'))
    p.add_argument('--runs', nargs='*')
    p.add_argument('--workers', type=int, default=1)
    a = p.parse_args()
    (run if a.step == 'run' else report)(a)
