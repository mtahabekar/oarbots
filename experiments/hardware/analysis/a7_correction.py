#!/usr/bin/env python3
"""A7. Visual correction on hardware, and the twin and estimator against a withheld camera
(docs/fabric-analysis-procedure.md §8 A7). `fabric_run.sh paper a7 <step>`:

  replay   GPU: each closed-loop run's commanded window replayed three ways from the live twin's recorded state at the
           window start, with the run's own configuration and obstacle (as prediction_eval rebuilds it), on the recorded
           grips: free (no correction), corrected (fabric_twin.feedback.Nudger fed the recorded estimates exactly as the
           live node did: an analysis takes effect at twin time max(measurement, received - delay), against the twin state
           at its measurement time), and the live record. Each scored on raw depth (M3 per camera), clearance gap M4
           (real third-closest depth point vs the twin's own capsule clearance), and, where Silver's wrist camera was up,
           on Silver's depth (never used by the estimator or the twin), together with the estimator itself. Also the
           replay check: corrected vs live particle distance (the A4 pre-check), and free vs live.
           Per run JSON in WORK/a7/replay.
  report   correction.csv and withheld.csv; paired differences (corrected - free) with Wilcoxon over runs.
"""
import argparse
import csv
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
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'a7'
WORK = catalog.WORK / 'a7'
POINTS = 256


def stats(r):
    r = np.asarray(r, float)
    r = r[np.isfinite(r)]
    if len(r) < 20:
        return None
    return dict(points=int(len(r)), median_mm=float(np.median(r) * 1e3),
                mad_mm=float(np.median(np.abs(r - np.median(r))) * 1e3),
                p95_abs_mm=float(np.percentile(np.abs(r), 95) * 1e3),
                rms_tanh50_mm=float(np.sqrt(np.mean((.05 * np.tanh(r / .05)) ** 2)) * 1e3))


def replay_one(rid):
    os.environ.setdefault('WARP_CACHE_PATH', '/tmp/oarbots-fabric-audit-gpu')
    sys.path.insert(0, str(catalog.REPO / 'src/fabric_twin'))
    sys.path.insert(0, str(catalog.REPO / 'scripts/hw'))
    from scipy.ndimage import zoom
    from fabric_twin.cloth import TwinCloth
    from fabric_twin.feedback import Nudger
    from fabric_twin.identify import signed_residuals
    from fabric_twin.node import load_twin_config
    from prediction_eval import obstacle_for
    import a1_contact
    run = catalog.BY_ID[rid]
    out_path = WORK / 'replay' / f"{rid.replace('/', '_')}.json"
    if out_path.exists():
        return rid
    t_start = time.time()
    loaded = load_twin_config(run.folder / 'cell/twin.yaml')
    spec, fb = obstacle_for(run.folder, loaded[0]), loaded[1]
    delay_ns = int(hwdata.delay_sec(run) * 1e9)
    tw = hwdata.twin(run)
    t_ns, pos, vel = tw['times_ns'], tw['positions'], tw['velocities']
    c_ns, corners = tw['corners_ns'], tw['corners'].astype(float)
    dep = np.load(hwdata.data_file(run, 'twin.depth.npz'))
    d_ns, cams, offs = dep['stamps_ns'], dep['camera'], np.r_[0, np.cumsum(dep['counts'])]
    allp = dep['points']
    est = np.load(hwdata.data_file(run, 'estimate.npz'))
    use = ~est['predicted']
    e_meas, e_recv = est['measurement_ns'][use], est['received_ns'][use]
    e_q, e_v, e_cov = est['positions'][use].astype(float), est['velocities'][use].astype(float), est['covariance'][use].astype(float)
    e_vis, e_deg = est['visibility'][use].astype(float), est['degraded'][use]
    rows_ = cols_ = int(round(np.sqrt(e_q.shape[1])))
    order = np.argsort(np.maximum(e_meas, e_recv - delay_ns), kind='stable')
    apply_at = np.maximum(e_meas, e_recv - delay_ns)[order]
    capsule = (hwdata.obstacle(run) or {}).get('capsule')
    silver = a1_contact.silver_depth(run) if (run.data / 'bag/bag_0.mcap').exists() else None
    iv = hwdata.deadman_intervals(run)
    w0, w1 = int(iv[0][0] * 1e9), int(iv[-1][1] * 1e9)
    frames = np.flatnonzero((c_ns >= w0) & (c_ns <= w1))
    i0 = int(np.argmin(np.abs(t_ns - c_ns[frames[0]])))
    free, corr = TwinCloth(spec, corners[frames[0]]), TwinCloth(spec, corners[frames[0]])
    for cl in (free, corr):
        cl.targets = cl.to_twin(corners[frames[0]])
        cl.set_state(pos[i0].astype(float), vel[i0].astype(float))
        cl.set_external(np.zeros((cl.count, 3)))
    grid = np.lexsort((free.uv[:, 0], free.uv[:, 1])).reshape(spec.cells_y + 1, spec.cells_x + 1)
    nudger = Nudger(corr, rows_, cols_, fb)
    history = deque(maxlen=120)
    k_est = int(np.searchsorted(apply_at, c_ns[frames[0]], side='right'))   # estimates before the window are skipped
    last_meas, replaced, applied = None, 0, 0
    # depth frames -> the twin frame at or just after their capture time (within 50 ms)
    dsel = np.flatnonzero((d_ns >= c_ns[frames[0]]) & (d_ns <= c_ns[frames[-1]]))
    jd = np.searchsorted(c_ns, d_ns[dsel])
    by_frame = {}
    for d, j in zip(dsel, jd):
        if j < len(c_ns) and abs(int(c_ns[j]) - int(d_ns[d])) <= 50e6:
            by_frame.setdefault(int(j), []).append(int(d))
    sil = {}
    if silver is not None and len(silver['t']):
        s_ns = (silver['t'] * 1e9).astype(np.int64)
        ssel = np.flatnonzero((s_ns >= c_ns[frames[0]]) & (s_ns <= c_ns[frames[-1]]))
        js = np.searchsorted(c_ns, s_ns[ssel])
        for s, j in zip(ssel, js):
            if j < len(c_ns) and abs(int(c_ns[j]) - int(s_ns[s])) <= 50e6:
                sil.setdefault(int(j), []).append(int(s))
    e_meas_sorted = e_meas[order]
    res = {m: {} for m in ('free', 'corrected', 'live')}
    res_silver = {m: [] for m in ('free', 'corrected', 'live', 'estimate')}
    gap = {m: [] for m in ('free', 'corrected', 'live')}
    match = {'corrected': [], 'free': []}
    rng = np.random.default_rng(0)
    for n_frame, j in enumerate(frames):
        g = corners[j]
        free.step(g)
        corr.step(g)
        q, v = corr.state()
        history.append((int(c_ns[j]), q, v))
        while k_est < len(order) and apply_at[k_est] <= c_ns[j]:
            e = order[k_est]
            k_est += 1
            stamp = int(e_meas[e])
            h = min(history, key=lambda x: abs(x[0] - stamp))
            if abs(h[0] - stamp) > 1.5e9 * spec.frame_dt or (last_meas is not None and stamp <= last_meas):
                continue
            dt = 1 / 15 if last_meas is None else min(.5, max(1e-3, (stamp - last_meas) / 1e9))
            last_meas = stamp
            force, info = nudger.force(h[1], h[2], e_q[e], e_v[e], e_cov[e].reshape(-1, 6, 6), e_vis[e], dt)
            applied += 1
            if info.get('diverged') and not e_deg[e]:
                corr.place_from_mesh(e_q[e], rows_, cols_, corr.to_world(corr.targets), e_v[e])
                nudger.reset()
                corr.set_external(np.zeros((corr.count, 3)))
                history.clear()
                replaced += 1
                continue
            corr.set_external(force)
        need_depth, need_sil = j in by_frame, j in sil
        if not (need_depth or need_sil or n_frame % 15 == 0):
            continue
        qf = free.state()[0]
        qc = corr.state()[0]
        il = int(np.argmin(np.abs(t_ns - c_ns[j])))
        ql = pos[il].astype(float) if abs(int(t_ns[il]) - int(c_ns[j])) <= 20e6 else None
        if n_frame % 15 == 0 and ql is not None and n_frame >= 60:
            match['corrected'].append(float(np.linalg.norm(qc - ql, axis=1).mean()))
            match['free'].append(float(np.linalg.norm(qf - ql, axis=1).mean()))
        for d in by_frame.get(j, []):
            p = allp[offs[d]:offs[d + 1]].astype(float)
            if len(p) < 20:
                continue
            real = np.sort(hwdata.capsule_distance(p, capsule))[2] if capsule is not None and len(p) >= 50 else np.nan
            if len(p) > POINTS:
                p = p[rng.choice(len(p), POINTS, replace=False)]
            for m, qq in (('free', qf), ('corrected', qc), ('live', ql)):
                if qq is None:
                    continue
                res[m].setdefault(int(cams[d]), []).append(signed_residuals(qq, grid, p))
                if capsule is not None and np.isfinite(real):
                    gap[m].append(real - float(hwdata.capsule_distance(qq, capsule).min()))
        for s in sil.get(j, []):
            p = silver['points'][silver['offsets'][s]:silver['offsets'][s + 1]].astype(float)
            if len(p) < 20:
                continue
            if len(p) > POINTS:
                p = p[rng.choice(len(p), POINTS, replace=False)]
            for m, qq in (('free', qf), ('corrected', qc), ('live', ql)):
                if qq is not None:
                    res_silver[m].append(signed_residuals(qq, grid, p))
            ke = int(np.argmin(np.abs(e_meas_sorted - c_ns[j])))
            if abs(int(e_meas_sorted[ke]) - int(c_ns[j])) <= 50e6:
                eq = e_q[order[ke]].reshape(rows_, cols_, 3)
                fine = np.stack([zoom(eq[..., a], (spec.cells_x) / (cols_ - 1) + 1e-9, order=1) for a in range(3)], -1)
                fgrid = np.arange(fine.shape[0] * fine.shape[1]).reshape(fine.shape[:2])
                res_silver['estimate'].append(signed_residuals(fine.reshape(-1, 3), fgrid, p))
    out = dict(run=rid, label=run.label, window_s=[c_ns[frames[0]] / 1e9, c_ns[frames[-1]] / 1e9], frames=len(frames),
               estimates_applied=applied, replaced=replaced, feedback_enabled=bool(fb.enabled),
               seconds=round(time.time() - t_start, 1))
    for m in res:
        out[m] = {str(c): stats(np.concatenate(v)) for c, v in res[m].items()}
        allr = [np.concatenate(v) for v in res[m].values()]
        out[m]['all'] = stats(np.concatenate(allr)) if allr else None
        out[m]['m4_median_m'] = float(np.median(gap[m])) if gap[m] else None
        out[m]['m4_p5_m'] = float(np.percentile(gap[m], 5)) if gap[m] else None
        out[m]['silver'] = stats(np.concatenate(res_silver[m])) if res_silver[m] else None
    out['estimate_silver'] = stats(np.concatenate(res_silver['estimate'])) if res_silver['estimate'] else None
    out['live_match_mm'] = {k: dict(mean=1e3 * float(np.mean(v)), p95=1e3 * float(np.percentile(v, 95))) if v else None
                            for k, v in match.items()}
    out_path.write_text(json.dumps(out, indent=1, default=float))
    print(f"{rid} {run.label}: live match corrected {out['live_match_mm']['corrected']} free {out['live_match_mm']['free']}; "
          f"all-cam RMS free {(out['free']['all'] or {}).get('rms_tanh50_mm', np.nan):.1f} corrected "
          f"{(out['corrected']['all'] or {}).get('rms_tanh50_mm', np.nan):.1f} live {(out['live']['all'] or {}).get('rms_tanh50_mm', np.nan):.1f} mm "
          f"({out['seconds']} s, {applied} estimates)", flush=True)
    return rid


def replay(a):
    (WORK / 'replay').mkdir(parents=True, exist_ok=True)
    runs = catalog.closed_loop()
    if a.runs:
        runs = [r for r in runs if any(x in r.id for x in a.runs)]
    if a.workers <= 1:
        for r in runs:
            replay_one(r.id)
    else:
        with ProcessPoolExecutor(a.workers) as pool:
            list(pool.map(replay_one, [r.id for r in runs]))
    write_provenance(WORK / 'replay', step='a7 replay', params=dict(points=POINTS), runs=runs)


def report(a):
    from scipy.stats import wilcoxon
    rows, wrows = [], []
    for p in sorted((WORK / 'replay').glob('*.json')):
        if p.name.startswith('provenance'):        # provenance.json and the per-step provenance_<step>.json
            continue
        d = json.loads(p.read_text())
        r = catalog.BY_ID[d['run']]
        row = dict(run=d['run'], label=d['label'], experiment=r.experiment, estimates_applied=d['estimates_applied'],
                   replaced=d['replaced'], match_corrected_mean_mm=(d['live_match_mm']['corrected'] or {}).get('mean'),
                   match_corrected_p95_mm=(d['live_match_mm']['corrected'] or {}).get('p95'),
                   match_free_mean_mm=(d['live_match_mm']['free'] or {}).get('mean'))
        for m in ('free', 'corrected', 'live'):
            s = d[m].get('all') or {}
            row.update({f'{m}_{k}': s.get(k) for k in ('median_mm', 'mad_mm', 'p95_abs_mm', 'rms_tanh50_mm')})
            row[f'{m}_m4_median_m'] = d[m].get('m4_median_m')
        rows.append(row)
        w = dict(run=d['run'], label=d['label'])
        for m in ('free', 'corrected', 'live'):
            s = d[m].get('silver') or {}
            w.update({f'{m}_silver_{k}': s.get(k) for k in ('points', 'median_mm', 'p95_abs_mm', 'rms_tanh50_mm')})
        s = d.get('estimate_silver') or {}
        w.update({f'estimate_silver_{k}': s.get(k) for k in ('points', 'median_mm', 'p95_abs_mm', 'rms_tanh50_mm')})
        wrows.append(w)
    write_csv(OUT / 'correction.csv', rows)
    write_csv(OUT / 'withheld.csv', [w for w in wrows if w.get('free_silver_points')])
    tests = {}
    for metric in ('rms_tanh50_mm', 'p95_abs_mm'):
        for a_, b_ in (('corrected', 'free'), ('live', 'free'), ('live', 'corrected')):
            x = np.array([r[f'{a_}_{metric}'] - r[f'{b_}_{metric}'] for r in rows
                          if r[f'{a_}_{metric}'] is not None and r[f'{b_}_{metric}'] is not None])
            if len(x) >= 3:
                tests[f'{a_} - {b_} ({metric})'] = dict(n=int(len(x)), median=float(np.median(x)),
                                                       improved=int((x < 0).sum()), p=float(wilcoxon(x).pvalue))
        xs = [w for w in wrows if w.get('free_silver_rms_tanh50_mm') is not None]
        if len(xs) >= 3:
            x = np.array([w['corrected_silver_rms_tanh50_mm'] - w['free_silver_rms_tanh50_mm'] for w in xs])
            tests['Silver (withheld): corrected - free (rms_tanh50_mm)'] = dict(
                n=len(x), median=float(np.median(x)), improved=int((x < 0).sum()), p=float(wilcoxon(x).pvalue))
    m = [r['match_corrected_mean_mm'] for r in rows if r['match_corrected_mean_mm'] is not None]
    f = [r['match_free_mean_mm'] for r in rows if r['match_free_mean_mm'] is not None]
    tests['replay check: corrected vs live, mean particle distance (mm)'] = dict(median=float(np.median(m)), max=float(np.max(m)), n=len(m))
    tests['free vs live, mean particle distance (mm)'] = dict(median=float(np.median(f)), max=float(np.max(f)), n=len(f))
    (OUT / 'tests.json').write_text(json.dumps(tests, indent=1))
    for k, v in tests.items():
        print(f'{k:60s} {v}')
    write_provenance(OUT, step='a7 report', inputs=sorted((WORK / 'replay').glob('*.json')))


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['replay', 'report'])
    ap.add_argument('--runs', nargs='*')
    ap.add_argument('--workers', type=int, default=2)
    a = ap.parse_args()
    dict(replay=replay, report=report)[a.step](a)


if __name__ == '__main__':
    main()
