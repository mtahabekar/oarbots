#!/usr/bin/env python3
"""Twin vs estimate on the recorded closed-loop runs, by region (prep for hardware round 2, 2026-12-06).
`fabric_run.sh paper mismatch [--runs ID ...]` (CPU, recorded data only).

For every recorded estimator analysis inside the commanded window, the live twin (twin.npz, interpolated
to the analysis's measurement time) is sampled at the estimator's 8 x 8 vertices and compared with the
estimate (estimate.npz). Reported per region of the sheet:

  corner     the four held corners: do twin and estimate hold the sheet at the same grips?
  edge band  non-corner vertices within EDGE_M of an edge (0 and 12 cm on the 8 x 8 mesh)
  interior   the rest (24 and 36 cm in)

with the estimate's own standard deviation (ensemble spread), how often each region was observed by a
camera (FabricState visibility), the correlation of that standard deviation with the disagreement, and the
share of analyses flagged degraded. Also the corner disagreement split by whether the human grip was
beyond the sheet's reach (span > rest x 1.002, where the twin pulled the hand in and the estimator did not).
Output: RESULTS/hw2/mismatch.json and mismatch_runs.csv.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402

OUT = catalog.RESULTS / 'hw2'
EDGE_M = .121
SHEET = .84
CORNERS = [0, 7, 56, 63]


def regions(rows=8):
    u = np.linspace(0, 1, rows)
    uu, vv = np.meshgrid(u, u)
    d = np.minimum.reduce([uu, 1 - uu, vv, 1 - vv]).ravel() * SHEET
    corner = np.isin(np.arange(rows * rows), CORNERS)
    return {'corner': corner, 'edge': (d <= EDGE_M) & ~corner, 'interior': d > EDGE_M}


def bilinear(grid, uv):
    """grid (n, n, 3) row-major in v, u; uv (m, 2) in [0, 1]."""
    n = grid.shape[0]
    x, y = uv[:, 0] * (n - 1), uv[:, 1] * (n - 1)
    i, j = np.minimum(x.astype(int), n - 2), np.minimum(y.astype(int), n - 2)
    a, b = (x - i)[:, None], (y - j)[:, None]
    return (grid[j, i] * (1 - a) * (1 - b) + grid[j, i + 1] * a * (1 - b) + grid[j + 1, i] * (1 - a) * b
            + grid[j + 1, i + 1] * a * b)


def one(run):
    tw, est = hwdata.twin(run), np.load(hwdata.data_file(run, 'estimate.npz'))
    t_ns, uv = tw['times_ns'], tw['uv']
    n = int(round(np.sqrt(len(uv))))
    order = np.lexsort((uv[:, 0], uv[:, 1]))
    pos = tw['positions'][:, order].reshape(len(t_ns), n, n, 3).astype(float)
    m_ns = est['measurement_ns']
    keep = ~est['predicted']
    iv = hwdata.deadman_intervals(run)
    w0, w1 = int(iv[0][0] * 1e9), int(iv[-1][1] * 1e9)
    keep &= (m_ns >= w0) & (m_ns <= w1)
    E, cov, vis, deg = (est['positions'][keep].astype(float), est['covariance'][keep], est['visibility'][keep],
                        est['degraded'][keep])
    m_ns = m_ns[keep]
    rows = int(round(np.sqrt(E.shape[1])))
    g = np.linspace(0, 1, rows)
    gu, gv = np.meshgrid(g, g)
    evu = np.column_stack((gu.ravel(), gv.ravel()))
    j = np.searchsorted(t_ns, m_ns)
    ok = (j > 0) & (j < len(t_ns))
    ok[ok] &= (t_ns[j[ok]] - t_ns[j[ok] - 1]) < 2e8
    err, sig, vv, dg = [], [], [], []
    for k in np.flatnonzero(ok):
        a = (m_ns[k] - t_ns[j[k] - 1]) / (t_ns[j[k]] - t_ns[j[k] - 1])
        twin_at = bilinear((1 - a) * pos[j[k] - 1] + a * pos[j[k]], evu)
        err.append(E[k] - twin_at)
        sig.append(np.sqrt(np.trace(cov[k][:, :3, :3], axis1=1, axis2=2) / 3))
        vv.append(vis[k])
        dg.append(deg[k])
    if not err:
        return None
    err, sig, vv, dg = np.array(err), np.array(sig), np.array(vv), np.array(dg)
    dist = np.linalg.norm(err, axis=2)
    # was a hand beyond reach at that time? (the estimate's own corners are the measured grips)
    c = E[ok][:, CORNERS]
    spans = {(0, 2): SHEET, (1, 3): SHEET, (2, 3): SHEET, (0, 3): SHEET * 2 ** .5, (1, 2): SHEET * 2 ** .5}
    beyond = np.zeros(len(c), bool)
    for (a_, b_), rest in spans.items():
        beyond |= np.linalg.norm(c[:, a_] - c[:, b_], axis=1) > rest * 1.002
    out = dict(run=run.id, label=run.label, analyses=int(len(err)), degraded_share=float(dg.mean()),
               hand_beyond_reach_share=float(beyond.mean()))
    for name, m in regions(rows).items():
        d, s, o = dist[:, m], sig[:, m], vv[:, m]
        out[name] = dict(p50_cm=float(np.median(d) * 100), p95_cm=float(np.percentile(d, 95) * 100),
                         z_p50_cm=float(np.median(err[:, m, 2]) * 100), sigma_p50_cm=float(np.median(s) * 100),
                         observed_share=float((o == 1).mean()), inferred_share=float((o == 0).mean()),
                         stale_share=float((o == 2).mean()),
                         r_sigma_vs_error=float(np.corrcoef(s.ravel(), d.ravel())[0, 1]) if d.size > 2 else None)
    cd = dist[:, CORNERS]
    out['corner_by_reach'] = dict(
        within_p50_cm=float(np.median(cd[~beyond]) * 100) if (~beyond).any() else None,
        beyond_p50_cm=float(np.median(cd[beyond]) * 100) if beyond.any() else None,
        robots_p50_cm=float(np.median(cd[:, :2]) * 100), hands_p50_cm=float(np.median(cd[:, 2:]) * 100),
        hands_p95_cm=float(np.percentile(cd[:, 2:], 95) * 100))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--runs', nargs='*')
    a = ap.parse_args()
    runs = [catalog.BY_ID[r] for r in a.runs] if a.runs else catalog.closed_loop()
    OUT.mkdir(parents=True, exist_ok=True)
    res = []
    for run in runs:
        try:
            r = one(run)
        except FileNotFoundError as e:
            print(f'{run.id}: skipped ({e})', flush=True)
            continue
        if r:
            res.append(r)
            print(f"{r['run']} {r['label']}: corner {r['corner']['p50_cm']:.1f} / edge {r['edge']['p50_cm']:.1f} / interior "
                  f"{r['interior']['p50_cm']:.1f} cm; hands beyond reach {100 * r['hand_beyond_reach_share']:.0f} %", flush=True)
    pooled = {}
    for name in ('corner', 'edge', 'interior'):
        pooled[name] = {k: float(np.median([r[name][k] for r in res if r[name][k] is not None]))
                        for k in res[0][name]}
    pooled['corner_by_reach'] = {k: float(np.median([r['corner_by_reach'][k] for r in res if r['corner_by_reach'][k] is not None]))
                                 for k in res[0]['corner_by_reach']}
    pooled['degraded_share'] = float(np.median([r['degraded_share'] for r in res]))
    pooled['hand_beyond_reach_share'] = float(np.median([r['hand_beyond_reach_share'] for r in res]))
    (OUT / 'mismatch.json').write_text(json.dumps(dict(runs=len(res), median_over_runs=pooled, per_run=res), indent=1))
    with open(OUT / 'mismatch_runs.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['run', 'label', 'analyses', 'degraded_share', 'beyond_reach_share'] +
                   [f'{r}_{k}' for r in ('corner', 'edge', 'interior') for k in ('p50_cm', 'p95_cm', 'sigma_p50_cm', 'observed_share')])
        for r in res:
            w.writerow([r['run'], r['label'], r['analyses'], round(r['degraded_share'], 3), round(r['hand_beyond_reach_share'], 3)] +
                       [round(r[g][k], 3) for g in ('corner', 'edge', 'interior')
                        for k in ('p50_cm', 'p95_cm', 'sigma_p50_cm', 'observed_share')])
    print(json.dumps(pooled, indent=1))


if __name__ == '__main__':
    main()
