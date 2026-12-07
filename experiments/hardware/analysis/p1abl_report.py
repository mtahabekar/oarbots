#!/usr/bin/env python3
"""Paper 1, S1 report: closed-loop ablations on the recorded hand motions (paper1/PLAN.md, 4 Dec 2026).
`fabric_run.sh paper closed run --variants p1off_free ...` (GPU, closed_motions.py) first, then `fabric_run.sh paper p1abl report` (CPU).

Per variant, pooled over the 23 E3/E4 carries' samples (15 Hz), with carry-bootstrap 95 % intervals: collision (a particle of the
simulated sheet inside the obstacle reference surface), below the desired clearance, clearance p5, mean change of the command from
the nominal, grasps beyond their rest span, robot deviation from the recorded path. Paired per-carry differences against p1in14.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
from closed_motions import P1_VARIANTS, WORK  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'p1abl'
REST = np.array([.84, .84, .84, .84 * 2 ** .5, .84 * 2 ** .5])


def report(_a):
    OUT.mkdir(parents=True, exist_ok=True)
    files = {}
    for r in catalog.closed_loop():
        if r.experiment not in ('E3', 'E4'):
            continue
        for v in P1_VARIANTS:
            p = WORK / 'run' / f"{r.id.replace('/', '_')}_{v}.npz"
            if p.exists():
                files.setdefault(v, {})[r.id] = dict(np.load(p))
    common = sorted(set.intersection(*(set(x) for x in files.values())))
    rng = np.random.default_rng(0)
    out = dict(carries=len(common), variants=list(files), definition='collision = particle inside the reference surface; '
               'below = clearance < desired (9.5 cm); change = mean |u - u0| (cm/s); beyond = a grasp pair beyond its rest span')

    def metric(d):
        cl = d['clearance']
        return dict(collision=cl < 0, below=cl < d['margin'], clearance=100 * cl,
                    change=100 * np.linalg.norm(d['command'] - d['nominal'], axis=2).max(1),
                    beyond=(d['span'] - REST).max(1) > 0, deviation=100 * np.linalg.norm(d['robots'] - d['recorded'], axis=2).max(1))

    def boot(per, fn):
        x = fn(np.concatenate(per))
        b = [fn(np.concatenate([per[i] for i in rng.integers(0, len(per), len(per))])) for _ in range(2000)]
        return float(x), [float(v) for v in np.percentile(b, [2.5, 97.5])]
    groups = dict(all=common, e3=[i for i in common if catalog.BY_ID[i].experiment == 'E3'],
                  overpull=[i for i in common if catalog.BY_ID[i].experiment == 'E4'])
    for g, ids in groups.items():
        if not ids:
            continue
        for v in P1_VARIANTS:
            if v not in files:
                continue
            m = [metric(files[v][i]) for i in ids]
            res = {}
            for k, fn in (('collision', np.mean), ('below', np.mean), ('beyond', np.mean)):
                val, ci = boot([x[k].astype(float) for x in m], fn)
                res[k] = dict(share=val, ci=ci)
            res['clearance_p5_cm'] = boot([x['clearance'] for x in m], lambda y: np.percentile(y, 5))
            res['change_cm_s'] = boot([x['change'] for x in m], np.mean)
            res['deviation_cm_median'] = float(np.median(np.concatenate([x['deviation'] for x in m])))
            res['carries_with_collision'] = int(sum(x['collision'].any() for x in m))
            out.setdefault(g, {})[v] = res
            if g == 'all':
                print(f"{v:18s} collision {100 * res['collision']['share']:5.2f} % [{100 * res['collision']['ci'][0]:.2f}, {100 * res['collision']['ci'][1]:.2f}]"
                      f"  below {100 * res['below']['share']:5.1f} %  p5 {res['clearance_p5_cm'][0]:5.1f} cm  change {res['change_cm_s'][0]:4.1f} cm/s"
                      f"  beyond {100 * res['beyond']['share']:4.1f} %  carries {res['carries_with_collision']}", flush=True)
    # paired per-carry differences against the proposed filter
    ref = 'p1in14_free'
    for v in P1_VARIANTS:
        if v == ref or v not in files:
            continue
        for k in ('collision', 'below'):
            d = np.array([metric(files[v][i])[k].mean() - metric(files[ref][i])[k].mean() for i in common])
            b = [d[rng.integers(0, len(d), len(d))].mean() for _ in range(4000)]
            out.setdefault('paired_vs_p1in14', {}).setdefault(v, {})[k] = dict(
                mean_points=float(100 * d.mean()), ci=[float(100 * x) for x in np.percentile(b, [2.5, 97.5])],
                worse=int((d > 1e-9).sum()), better=int((d < -1e-9).sum()))
    (OUT / 'summary.json').write_text(json.dumps(out, indent=1) + '\n')
    write_provenance(OUT, step='p1abl report', params={}, runs=[catalog.BY_ID[i] for i in common])
    print(json.dumps(out.get('paired_vs_p1in14', {}), indent=1))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('step', choices=('report',))
    report(p.parse_args())
