#!/usr/bin/env python3
"""Primary test (1) of docs/fabric-analysis-procedure.md §10: contact with the CBF on vs off (E3), per obstacle and
pooled. `fabric_run.sh paper stats_primary`.

Per run (commanded window, bag deadman edges): M2 frames (depth inside the prism), whether any M2 frame (contact run),
real clearance p5 and min, frames below the margin (share). Fisher's exact test on contact runs; exact Mann-Whitney U on
the per-run metrics with the Hodges-Lehmann shift (on - off) and its 95 % interval (exact, from the pairwise
differences). Also hand speed per condition (confound: natural motion, not scripted). Writes
results/paper/stats/primary_contact.csv and .json.
"""
import csv
import json
import sys
from itertools import product
from pathlib import Path

import numpy as np
from scipy.stats import fisher_exact, mannwhitneyu

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'stats'


def per_run(r):
    fr = metrics.frames(r)
    w = fr['window'] & np.isfinite(fr['real_clear'])
    real = fr['real_clear'][w]
    m2 = int((np.nan_to_num(fr['inside_n'][w]) >= 3).sum())
    g, speed, _ = metrics.corner_speeds(r)
    on = hwdata.in_intervals(g + hwdata.delay_sec(r), hwdata.deadman_intervals(r))
    hs = speed[on][:, 2:].ravel()
    hs = hs[np.isfinite(hs)]
    return dict(run=r.id, obstacle=r.obstacle, cbf='on' if r.cbf else 'off', frames=int(w.sum()), m2_frames=m2,
                contact_run=int(m2 > 0), m2_share=m2 / max(int(w.sum()), 1), real_p5_cm=100 * float(np.percentile(real, 5)),
                real_min_cm=100 * float(real.min()), below_margin_share=float((real < hwdata.margin(r)).mean()),
                hand_p95_cms=100 * float(np.percentile(hs, 95)), hand_p50_cms=100 * float(np.median(hs)))


def hodges_lehmann(x, y, alpha=.05):
    """Shift x - y: median of all pairwise differences; exact CI from the Mann-Whitney critical value."""
    d = np.sort([a - b for a, b in product(x, y)])
    n, m = len(x), len(y)
    # k = the smallest u with P(U <= u) > alpha/2 under H0; exact distribution of U by recursion
    from functools import lru_cache

    @lru_cache(None)
    def count(i, j, u):
        if u < 0:
            return 0
        if i == 0 or j == 0:
            return 1 if u == 0 else 0
        return count(i - 1, j, u - j) + count(i, j - 1, u)
    from math import comb
    total = comb(n + m, n)
    cdf, k = 0., 0
    for u in range(n * m + 1):
        cdf += count(n, m, u) / total
        if cdf > alpha / 2:
            k = u
            break
    lo, hi = (d[k], d[len(d) - 1 - k]) if k < len(d) else (np.nan, np.nan)
    return float(np.median(d)), [float(lo), float(hi)]


def compare(rows, key):
    on = [r[key] for r in rows if r['cbf'] == 'on']
    off = [r[key] for r in rows if r['cbf'] == 'off']
    if len(on) < 2 or len(off) < 2:
        return None
    u = mannwhitneyu(on, off, alternative='two-sided', method='exact')
    hl, ci = hodges_lehmann(on, off)
    return dict(n_on=len(on), n_off=len(off), median_on=float(np.median(on)), median_off=float(np.median(off)),
                range_on=[float(min(on)), float(max(on))], range_off=[float(min(off)), float(max(off))],
                mann_whitney_U=float(u.statistic), p=float(u.pvalue), hodges_lehmann_on_minus_off=hl, hl_ci95=ci)


def main():
    runs = catalog.select(experiment='E3')
    rows = [per_run(r) for r in runs]
    OUT.mkdir(parents=True, exist_ok=True)
    with open(OUT / 'primary_contact.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    res = {}
    for name, sel in (('pooled', rows), ('box_1', [r for r in rows if r['obstacle'] == 'box_1']),
                      ('box_2', [r for r in rows if r['obstacle'] == 'box_2'])):
        on = [r for r in sel if r['cbf'] == 'on']
        off = [r for r in sel if r['cbf'] == 'off']
        table = [[sum(r['contact_run'] for r in on), len(on) - sum(r['contact_run'] for r in on)],
                 [sum(r['contact_run'] for r in off), len(off) - sum(r['contact_run'] for r in off)]]
        odds, p = fisher_exact(table)
        res[name] = dict(contact_runs_on=f'{table[0][0]} of {len(on)}', contact_runs_off=f'{table[1][0]} of {len(off)}',
                         fisher_p=float(p), **{k: compare(sel, k) for k in ('m2_frames', 'm2_share', 'real_p5_cm',
                                                                             'below_margin_share', 'hand_p95_cms')})
    (OUT / 'primary_contact.json').write_text(json.dumps(res, indent=1, default=float))
    for name, v in res.items():
        print(f"{name}: contact runs on {v['contact_runs_on']}, off {v['contact_runs_off']}, Fisher p = {v['fisher_p']:.4f}")
        for k in ('m2_frames', 'real_p5_cm', 'below_margin_share', 'hand_p95_cms'):
            c = v[k]
            if c:
                print(f"   {k:20s} on {c['median_on']:8.2f} ({c['range_on'][0]:.2f}..{c['range_on'][1]:.2f})  off "
                      f"{c['median_off']:8.2f} ({c['range_off'][0]:.2f}..{c['range_off'][1]:.2f})  p = {c['p']:.4f}  "
                      f"HL shift {c['hodges_lehmann_on_minus_off']:+.2f} CI {np.round(c['hl_ci95'], 2).tolist()}")
    write_provenance(OUT, step='stats primary contact', runs=runs)


if __name__ == '__main__':
    main()
