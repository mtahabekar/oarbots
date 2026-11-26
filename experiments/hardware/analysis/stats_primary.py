#!/usr/bin/env python3
"""Primary test (1) of docs/fabric-analysis-procedure.md §10: contact with the CBF on vs off (E3), per obstacle and
pooled. `fabric_run.sh paper stats_primary`.

Per run (commanded window, bag deadman edges): M2 frames (depth inside the prism), whether any M2 frame (contact run),
real clearance p5 and min, frames below the margin (share). Fisher's exact test on contact runs; on the per-run metrics
an exhaustive permutation of the run labels on the rank-sum statistic (average ranks: exact with the tied zero counts),
pooled and stratified by obstacle, with the Hodges-Lehmann shift (on - off), its Moses 95 % interval and the difference
of medians. Inclusion sensitivity: the excluded E3 runs that have commanded depth frames added back (Fisher).
Also hand speed per condition (confound: natural motion, not scripted). All tests were chosen after seeing the data
(post hoc, exploratory; audit of 25 Nov). Writes results/paper/stats/primary_contact.csv and .json.
"""
import csv
import json
import sys
from itertools import combinations, product
from pathlib import Path

import numpy as np
from scipy.stats import fisher_exact, mannwhitneyu, rankdata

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


def u_null_cdf(n, m):
    """Exact null distribution of the Mann-Whitney U (no ties): P(U <= u) for u = 0..n*m."""
    from functools import lru_cache
    from math import comb

    @lru_cache(None)
    def count(i, j, u):
        if u < 0:
            return 0
        if i == 0 or j == 0:
            return 1 if u == 0 else 0
        return count(i - 1, j, u - j) + count(i, j - 1, u)
    return np.cumsum([count(n, m, u) for u in range(n * m + 1)]) / comb(n + m, n)


def hodges_lehmann(x, y, alpha=.05):
    """Shift x - y: median of all pairwise differences; Moses interval from the exact U distribution.

    With c the smallest u with P(U <= u) > alpha/2, the interval is the c-th smallest and c-th largest pairwise
    difference (the code before 25 Nov took the (c+1)-th, one step too narrow). Exact for continuous, untied data;
    with ties (zero frame counts) it is approximate and is labelled so."""
    d = np.sort([a - b for a, b in product(x, y)])
    c = int(np.argmax(u_null_cdf(len(x), len(y)) > alpha / 2))
    lo, hi = (d[c - 1], d[len(d) - c]) if c >= 1 else (-np.inf, np.inf)
    return float(np.median(d)), [float(lo), float(hi)]


def _rank_sum_stat(values, labels, strata):
    """Sum over strata of the CBF-on rank sum minus its null mean (average ranks for ties, ranked within stratum)."""
    s = 0.
    for g in np.unique(strata):
        k = strata == g
        r = rankdata(values[k])
        s += r[labels[k]].sum() - labels[k].sum() * (k.sum() + 1) / 2
    return s


def permutation_p(on, off, strata_on=None, strata_off=None):
    """Two-sided exhaustive permutation of the run labels on the (stratified) Wilcoxon rank-sum statistic.

    Average ranks handle ties exactly (the no-ties exact Mann-Whitney distribution does not). With strata, labels are
    permuted within each stratum (obstacle), keeping its on/off counts."""
    values = np.r_[on, off].astype(float)
    labels = np.r_[np.ones(len(on), bool), np.zeros(len(off), bool)]
    strata = np.r_[strata_on, strata_off] if strata_on is not None else np.zeros(len(values), int)
    observed = _rank_sum_stat(values, labels, strata)
    groups = [np.flatnonzero(strata == g) for g in np.unique(strata)]
    choices = [list(combinations(ix, int(labels[ix].sum()))) for ix in groups]
    stats = []
    for pick in product(*choices):
        lab = np.zeros(len(values), bool)
        for ids in pick:
            lab[list(ids)] = True
        stats.append(_rank_sum_stat(values, lab, strata))
    stats = np.abs(np.asarray(stats))
    return float(np.mean(stats >= abs(observed) - 1e-9)), len(stats)


def compare(rows, key, stratify=False):
    on = [r[key] for r in rows if r['cbf'] == 'on']
    off = [r[key] for r in rows if r['cbf'] == 'off']
    if len(on) < 2 or len(off) < 2:
        return None
    u = mannwhitneyu(on, off, alternative='two-sided', method='asymptotic')
    hl, ci = hodges_lehmann(on, off)
    p, n_perm = permutation_p(on, off)
    ties = len(on) + len(off) - len(np.unique(np.r_[on, off]))
    out = dict(n_on=len(on), n_off=len(off), median_on=float(np.median(on)), median_off=float(np.median(off)),
               difference_of_medians=float(np.median(on) - np.median(off)),
               range_on=[float(min(on)), float(max(on))], range_off=[float(min(off)), float(max(off))],
               mann_whitney_U=float(u.statistic), p=p, p_method=f'exhaustive label permutation, average ranks ({n_perm})',
               tied_values=int(ties), hodges_lehmann_on_minus_off=hl, hl_ci95=ci,
               hl_ci_method='Moses, exact U distribution' + (' (approximate: tied values)' if ties else ''),
               inference='post hoc, exploratory association; one session, exchangeability of runs assumed')
    if stratify:
        so = np.array([r['obstacle'] for r in rows if r['cbf'] == 'on'])
        sf = np.array([r['obstacle'] for r in rows if r['cbf'] == 'off'])
        out['p_stratified_by_obstacle'], out['n_stratified_permutations'] = permutation_p(on, off, so, sf)
    return out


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
                         fisher_p=float(p), **{k: compare(sel, k, stratify=name == 'pooled')
                                               for k in ('m2_frames', 'm2_share', 'real_p5_cm', 'below_margin_share',
                                                         'hand_p95_cms')})
    # inclusion sensitivity: excluded E3 runs that still have commanded depth frames
    added = []
    for r in catalog.select(experiment='E3', kept=False):
        if not r.excluded:
            continue
        try:
            row = per_run(r)
        except Exception as e:       # no usable window (e.g. restarted run)
            added.append(dict(run=r.id, reason=r.excluded, usable=False, note=str(e)[:120]))
            continue
        row.update(reason=r.excluded, usable=row['frames'] > 0)
        added.append(row)
    use = rows + [a for a in added if a.get('usable')]
    on = [r for r in use if r['cbf'] == 'on']
    off = [r for r in use if r['cbf'] == 'off']
    table = [[sum(r['contact_run'] for r in on), len(on) - sum(r['contact_run'] for r in on)],
             [sum(r['contact_run'] for r in off), len(off) - sum(r['contact_run'] for r in off)]]
    res['inclusion_sensitivity'] = dict(
        added=[{k: a.get(k) for k in ('run', 'cbf', 'reason', 'usable', 'frames', 'm2_frames', 'real_p5_cm', 'note')}
               for a in added],
        contact_runs_on=f'{table[0][0]} of {len(on)}', contact_runs_off=f'{table[1][0]} of {len(off)}',
        fisher_p=float(fisher_exact(table)[1]))
    (OUT / 'primary_contact.json').write_text(json.dumps(res, indent=1, default=float))
    for name, v in res.items():
        print(f"{name}: contact runs on {v['contact_runs_on']}, off {v['contact_runs_off']}, Fisher p = {v['fisher_p']:.4f}")
        if name == 'inclusion_sensitivity':
            print('   added: ' + ', '.join(f"{a['run']} ({a.get('cbf')}, usable {a.get('usable')}, frames "
                                         f"{a.get('frames')}, M2 {a.get('m2_frames')})" for a in v['added']))
            continue
        for k in ('m2_frames', 'real_p5_cm', 'below_margin_share', 'hand_p95_cms'):
            c = v[k]
            if c:
                strat = f"  strat p = {c['p_stratified_by_obstacle']:.5f}" if 'p_stratified_by_obstacle' in c else ''
                print(f"   {k:20s} on {c['median_on']:8.2f} ({c['range_on'][0]:.2f}..{c['range_on'][1]:.2f})  off "
                      f"{c['median_off']:8.2f} ({c['range_off'][0]:.2f}..{c['range_off'][1]:.2f})  p = {c['p']:.5f}{strat}  "
                      f"HL {c['hodges_lehmann_on_minus_off']:+.2f} CI {np.round(c['hl_ci95'], 2).tolist()}  "
                      f"diff of medians {c['difference_of_medians']:+.2f}")
    write_provenance(OUT, step='stats primary contact', runs=runs)


if __name__ == '__main__':
    main()
