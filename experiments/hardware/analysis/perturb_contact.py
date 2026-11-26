#!/usr/bin/env python3
"""Robustness of the E3 contact result to the measurement definitions (audit of 25 Nov, P0).
`fabric_run.sh paper perturb run`.

Recomputes, for every perturbation below, the per-run endpoints of primary test (1) on the 18 kept E3 runs (stats_primary:
commanded window, depth frames with >= 50 points): M2 frames (depth points inside the prism), contact run (any M2
frame), observed capsule clearance p5 (M1, third-closest point). Then the E3 comparison: Fisher on contact runs,
exhaustive label permutation on frames and p5 (pooled), Hodges-Lehmann shift. The grid was fixed before running and no
value is chosen from the outcome:

  obstacle_dx, obstacle_dy  prism footprint and capsule moved together by -2, -1, +1, +2 cm (registration)
  prism_top                 prism top -2, -1, +1, +2 cm (M2 only)
  footprint_offset          footprint grown / shrunk by 1 cm about its centroid (M2 only)
  capsule_radius            capsule radius -1, +1 cm (M1 only)
  depth_z                   every depth point moved -2, -1, +1, +2 cm in z (camera height calibration)
  m2_points                 M2 frame threshold 1, 5, 10 points (baseline 3)
  m2_persistence            an M2 frame counts only inside a run of >= 2 or >= 3 consecutive M2 frames of one camera
  time_offset               depth capture time shifted -0.25, -0.1, +0.1, +0.25 s against the CBF log before matching
                            the commanded window

Outputs results/paper/perturb/: perturbation.csv (one row per perturbation), per_run.csv, perturbation.json.
The baseline row must reproduce results/paper/stats/primary_contact.json.
"""
import argparse
import csv
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from itertools import combinations
from pathlib import Path

import numpy as np
from scipy.stats import fisher_exact, rankdata

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from provenance import write_provenance  # noqa: E402
from stats_primary import hodges_lehmann  # noqa: E402

OUT = catalog.RESULTS / 'perturb'
CM = .01


def grid():
    g = [('baseline', 0.)]
    g += [('obstacle_dx', s * CM) for s in (-2, -1, 1, 2)] + [('obstacle_dy', s * CM) for s in (-2, -1, 1, 2)]
    g += [('prism_top', s * CM) for s in (-2, -1, 1, 2)] + [('footprint_offset', s * CM) for s in (-1, 1)]
    g += [('capsule_radius', s * CM) for s in (-1, 1)] + [('depth_z', s * CM) for s in (-2, -1, 1, 2)]
    g += [('m2_points', v) for v in (1, 5, 10)] + [('m2_persistence', v) for v in (2, 3)]
    g += [('time_offset', v) for v in (-.25, -.1, .1, .25)]
    return g


def persistent(flag, cam, t, k):
    """flag kept only in runs of >= k consecutive flagged frames of the same camera (time order)."""
    out = np.zeros_like(flag)
    for c in np.unique(cam):
        idx = np.flatnonzero(cam == c)
        idx = idx[np.argsort(t[idx])]
        f = flag[idx]
        start = None
        for i in range(len(f) + 1):
            on = i < len(f) and f[i]
            if on and start is None:
                start = i
            elif not on and start is not None:
                if i - start >= k:
                    out[idx[start:i]] = True
                start = None
    return out


def run_one(rid):
    run = catalog.BY_ID[rid]
    dep = hwdata.depth(run)
    obs = hwdata.obstacle(run)
    capsule, prism = obs['capsule'], obs['prism']
    foot0, top0 = np.array(prism['footprint'], float), float(prism['top'])
    c = hwdata.cbf(run)
    win_c = hwdata.window_on(run, c)
    counts, t, cam = dep['counts'], dep['t'], dep['camera'].astype(int)
    cand = np.flatnonzero(counts >= 50)                     # M1 and the M2 frames of the test need >= 50 points
    pts = np.concatenate([dep['points'][dep['offsets'][j]:dep['offsets'][j + 1]] for j in cand]).astype(float)
    fidx = np.repeat(np.arange(len(cand)), counts[cand])
    starts = np.r_[0, np.cumsum(counts[cand])[:-1]]
    rows = []
    for name, v in grid():
        cap, foot, top, p = dict(capsule), foot0.copy(), top0, pts
        thr, persist, dt = 3, 1, 0.
        if name in ('obstacle_dx', 'obstacle_dy'):
            shift = np.array([v, 0.]) if name == 'obstacle_dx' else np.array([0., v])
            foot = foot + shift
            cap['center'] = list(np.asarray(capsule['center'], float)[:2] + shift) + list(capsule['center'][2:])
        elif name == 'prism_top':
            top = top0 + v
        elif name == 'footprint_offset':
            centre = foot0.mean(axis=0)
            r = np.linalg.norm(foot0 - centre, axis=1)
            foot = centre + (foot0 - centre) * ((r + v) / r)[:, None]
        elif name == 'capsule_radius':
            cap['radius'] = capsule['radius'] + v
        elif name == 'depth_z':
            p = pts + np.array([0., 0., v])
        elif name == 'm2_points':
            thr = int(v)
        elif name == 'm2_persistence':
            persist = int(v)
        elif name == 'time_offset':
            dt = v
        # commanded window per frame (as metrics.frames: nearest CBF update within 0.1 s)
        ci, cok = metrics.nearest(c['t'], t[cand] + dt, .1)
        win = cok & win_c[ci]
        d = hwdata.capsule_distance(p, cap)
        order = np.lexsort((d, fidx))
        third = d[order][starts + 2]                             # third-closest point per frame
        inside = np.bincount(fidx, hwdata.inside_polygon(p[:, :2], foot) & (p[:, 2] < top), minlength=len(cand))
        flag = inside >= thr
        if persist > 1:
            flag = persistent(flag, cam[cand], t[cand], persist)
        m2 = int((flag & win).sum())
        real = third[win]
        rows.append(dict(run=run.id, obstacle=run.obstacle, cbf='on' if run.cbf else 'off', perturbation=name, value=v,
                         frames=int(win.sum()), m2_frames=m2, contact_run=int(m2 > 0),
                         real_p5_cm=100 * float(np.percentile(real, 5)) if len(real) else np.nan))
    return rows


_COMBOS = {}


def perm_p(on, off):
    """Two-sided exhaustive label permutation on the rank sum (average ranks): as stats_primary.permutation_p, pooled."""
    x = np.r_[on, off].astype(float)
    ranks, k = rankdata(x), len(on)
    key = (len(x), k)
    if key not in _COMBOS:
        _COMBOS[key] = np.array(list(combinations(range(len(x)), k)))
    s = ranks[_COMBOS[key]].sum(1)
    centre = k * (len(x) + 1) / 2
    return float(np.mean(np.abs(s - centre) >= abs(ranks[:k].sum() - centre) - 1e-9))


def summarise(rows):
    out = []
    keys = list(dict.fromkeys((r['perturbation'], r['value']) for r in rows))
    for name, v in keys:
        sel = [r for r in rows if r['perturbation'] == name and r['value'] == v]
        on = [r for r in sel if r['cbf'] == 'on']
        off = [r for r in sel if r['cbf'] == 'off']
        con, coff = sum(r['contact_run'] for r in on), sum(r['contact_run'] for r in off)
        fp = fisher_exact([[con, len(on) - con], [coff, len(off) - coff]])[1]
        f_on, f_off = [r['m2_frames'] for r in on], [r['m2_frames'] for r in off]
        p_on, p_off = [r['real_p5_cm'] for r in on], [r['real_p5_cm'] for r in off]
        hl, ci = hodges_lehmann(p_on, p_off)
        out.append(dict(perturbation=name, value=v, contact_runs_on=f'{con}/{len(on)}', contact_runs_off=f'{coff}/{len(off)}',
                        fisher_p=round(float(fp), 4), frames_median_on=float(np.median(f_on)),
                        frames_median_off=float(np.median(f_off)), frames_p=round(perm_p(f_on, f_off), 5),
                        p5_median_on_cm=round(float(np.median(p_on)), 2), p5_median_off_cm=round(float(np.median(p_off)), 2),
                        p5_p=round(perm_p(p_on, p_off), 5), p5_hl_cm=round(hl, 2), p5_hl_ci95=[round(x, 2) for x in ci]))
    return out


def run(a):
    runs = catalog.select(experiment='E3')
    with ProcessPoolExecutor(a.workers) as pool:
        rows = [r for rr in pool.map(run_one, [r.id for r in runs]) for r in rr]
    OUT.mkdir(parents=True, exist_ok=True)
    write_csv(OUT / 'per_run.csv', rows)
    summ = summarise(rows)
    write_csv(OUT / 'perturbation.csv', summ)
    base = summ[0]
    ref = json.loads((catalog.RESULTS / 'stats/primary_contact.json').read_text())['pooled']
    check = dict(contact_on=base['contact_runs_on'] == ref['contact_runs_on'].replace(' of ', '/'),
                 contact_off=base['contact_runs_off'] == ref['contact_runs_off'].replace(' of ', '/'),
                 frames_on=base['frames_median_on'] == ref['m2_frames']['median_on'],
                 frames_off=base['frames_median_off'] == ref['m2_frames']['median_off'],
                 p5_on=abs(base['p5_median_on_cm'] - ref['real_p5_cm']['median_on']) < .01,
                 p5_off=abs(base['p5_median_off_cm'] - ref['real_p5_cm']['median_off']) < .01)
    rest = summ[1:]
    env = dict(
        perturbations=len(rest),
        fisher_p_range=[min(s['fisher_p'] for s in rest), max(s['fisher_p'] for s in rest)],
        fisher_p_above_005=[f"{s['perturbation']} {s['value']}" for s in rest if s['fisher_p'] > .05],
        contact_runs_on_range=sorted({s['contact_runs_on'] for s in rest}),
        contact_runs_off_range=sorted({s['contact_runs_off'] for s in rest}),
        frames_p_max=max(s['frames_p'] for s in rest), p5_p_max=max(s['p5_p'] for s in rest),
        p5_hl_range_cm=[min(s['p5_hl_cm'] for s in rest), max(s['p5_hl_cm'] for s in rest)],
        direction_preserved_all=all(s['frames_median_on'] < s['frames_median_off'] and
                                    s['p5_median_on_cm'] > s['p5_median_off_cm'] for s in rest))
    res = dict(baseline_reproduces_stats_primary=check, baseline=base, envelope=env, grid=[list(g) for g in grid()],
               note='Post hoc robustness check of an exploratory association; perturbation sizes fixed before running.')
    (OUT / 'perturbation.json').write_text(json.dumps(res, indent=1))
    print(f'baseline reproduces stats_primary: {check}')
    print(f"{'perturbation':18s} {'value':>6s}  contact on/off  Fisher p   frames on/off   p     p5 on/off cm   p    HL cm")
    for s in summ:
        print(f"{s['perturbation']:18s} {s['value']:6.2f}  {s['contact_runs_on']:>5s} {s['contact_runs_off']:>5s}  {s['fisher_p']:7.4f}  "
              f"{s['frames_median_on']:5.0f} {s['frames_median_off']:5.0f}  {s['frames_p']:.5f}  {s['p5_median_on_cm']:+6.1f} "
              f"{s['p5_median_off_cm']:+6.1f}  {s['p5_p']:.5f}  {s['p5_hl_cm']:+5.1f}")
    print(json.dumps(env, indent=1))
    write_provenance(OUT, step='perturb run', params=dict(grid=grid()), runs=runs,
                     inputs=[catalog.RESULTS / 'stats/primary_contact.json'])


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['run'])
    ap.add_argument('--workers', type=int, default=4)
    a = ap.parse_args()
    run(a)


if __name__ == '__main__':
    main()
