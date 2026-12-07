#!/usr/bin/env python3
"""A9. Filter on against off at the same hand height (paper_claude/v6, 30 Nov). `fabric_run.sh paper a9 run`.

The E3 carries (nine with the obstacle-avoidance filter on, nine off; order on, off, off, on, on, off, off, on ... on each of
two boxes) were pooled as depth frames in experiments/figures fig_avoidance (14.7 % against 1.8 % of the frames with sheet
points inside the obstacle). Nothing in that comparison controls what the person did, and the hands were lower with the filter
off. Here frames are compared at the same height of the hands above the obstacle's top, per obstacle:

  collision     >= 3 depth points inside the obstacle prism (M2), as everywhere else
  hand height   mean height of the two measured hands above the prism top, at the depth frame's capture time
  strata        obstacle x height bin (5 cm; 2.5 and 10 cm in the sensitivity table); a stratum counts when both conditions
                have frames in it, with weight n_on n_off / (n_on + n_off) (Mantel-Haenszel)
  uncertainty   bootstrap over whole carries (4000), and an exact permutation of the on/off labels of the carries within each
                obstacle (C(10,5) C(8,4) = 17 640), both on the matched difference, because frames in a carry are dependent
  sensitivity   bin width, the lower hand instead of the mean, 1 or 10 points as the threshold, only frames whose command the
                workspace limits did not clip (M10), hand speed added to the strata (below / above the 15 cm/s robot cap)

What it cannot remove: the operator is an author and knew the condition, the hands may answer the robots' motion, and depth
sees only visible points. Outputs: matched.json, matched_bins.csv, sensitivity.csv.
"""
import csv
import itertools
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'a9'
RNG = np.random.default_rng(0)


def load():
    out = []
    for r in catalog.RUNS:
        if not (r.kept and r.experiment == 'E3'):
            continue
        f, u, b = metrics.frames(r), metrics.updates(r), hwdata.bag(r)
        top = float(hwdata.obstacle(r)['prism']['top'])
        w = f['window'].astype(bool) & hwdata.in_intervals(f['t'], hwdata.deadman_intervals(r))
        h, ok = b['hands'], np.isfinite(b['hands']).all((1, 2))
        ht, z = b['hands_t'][ok], h[ok][:, :, 2] - top
        t = f['t'][w]
        near = np.abs(ht[np.clip(np.searchsorted(ht, t), 1, len(ht) - 1)] - t) < .25          # a hand sample near the frame
        k, kok = metrics.nearest(u['t'], t, .1)
        g, speed, _ = metrics.corner_speeds(r)
        out.append(dict(run=r.id, on=r.cbf, obstacle=r.obstacle, t=t[near], n=f['inside_n'][w][near],
                        mean=np.interp(t, ht, z.mean(1))[near], low=np.interp(t, ht, z.min(1))[near],
                        clipped=np.where(kok, u['m10'][k], False)[near], clear=f['real_clear'][w][near],
                        speed=metrics.interp_rows(g, speed, t)[near][:, 2:].max(1)))
    return out


def strata(d, height='mean', width=.05, speed=False, keep=None):
    s = np.floor(d[height] / width).astype(int) * 2
    if speed:
        s = s + (np.nan_to_num(d['speed']) > .15)
    return s


def tables(data, points=3, unclipped=False, **kw):
    """Per carry {stratum: (frames, collisions)}."""
    out = []
    for d in data:
        m = ~d['clipped'] if unclipped else np.ones(len(d['n']), bool)
        s, hit = strata(d, **kw)[m], (d['n'] >= points)[m]
        out.append({k: (int((s == k).sum()), int(hit[s == k].sum())) for k in np.unique(s)})
    return out


def matched(tab, data, labels):
    """Matched share of collision frames (off, on): Mantel-Haenszel weights over obstacle x stratum."""
    num, w_sum = np.zeros(2), 0.
    for ob in ('box_1', 'box_2'):
        c = {}
        for t, d, on in zip(tab, data, labels):
            if d['obstacle'] == ob:
                for k, (n, h) in t.items():
                    a = c.setdefault(k, np.zeros((2, 2)))
                    a[int(on)] += n, h
        for a in c.values():
            if a[0, 0] and a[1, 0]:
                w = a[0, 0] * a[1, 0] / a[:, 0].sum()
                num += w * a[:, 1] / a[:, 0]
                w_sum += w
    return num / w_sum


def evaluate(data, boot=4000, perm=True, **kw):
    tab, labels = tables(data, **kw), [d['on'] for d in data]
    off, on = matched(tab, data, labels)
    groups = [[i for i, d in enumerate(data) if d['obstacle'] == o and d['on'] == c] for o in ('box_1', 'box_2') for c in (False, True)]
    b = []
    for _ in range(boot):
        idx = [g[k] for g in groups for k in RNG.integers(0, len(g), len(g))]
        b.append(matched([tab[i] for i in idx], [data[i] for i in idx], [labels[i] for i in idx]))
    b = np.array(b)
    out = dict(off=off, on=on, difference=off - on, off_ci=np.percentile(b[:, 0], [2.5, 97.5]), on_ci=np.percentile(b[:, 1], [2.5, 97.5]),
               difference_ci=np.percentile(b[:, 0] - b[:, 1], [2.5, 97.5]))
    if perm:
        i1, i2 = ([i for i, d in enumerate(data) if d['obstacle'] == o] for o in ('box_1', 'box_2'))
        stat = []
        for a in itertools.combinations(i1, sum(labels[i] for i in i1)):
            for c in itertools.combinations(i2, sum(labels[i] for i in i2)):
                s = set(a) | set(c)
                x = matched(tab, data, [i in s for i in range(len(data))])
                stat.append(x[0] - x[1])
        out['permutations'], out['p_two_sided'] = len(stat), float(np.mean(np.abs(stat) >= abs(off - on) - 1e-12))
    return {k: v.tolist() if isinstance(v, np.ndarray) else float(v) if not isinstance(v, int) else v for k, v in out.items()}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    data = load()
    share = {c: (sum((d['n'] >= 3).sum() for d in data if d['on'] == c), sum(len(d['n']) for d in data if d['on'] == c)) for c in (False, True)}
    out = dict(carries={'off': sum(not d['on'] for d in data), 'on': sum(d['on'] for d in data)},
               raw={n: dict(frames=int(share[c][1]), collision=float(share[c][0] / share[c][1])) for n, c in (('off', False), ('on', True))},
               hand_height_median_cm={n: 100 * float(np.median(np.concatenate([d['mean'] for d in data if d['on'] == c])))
                                      for n, c in (('off', False), ('on', True))},
               hand_height_p5_cm={n: 100 * float(np.percentile(np.concatenate([d['mean'] for d in data if d['on'] == c]), 5))
                                  for n, c in (('off', False), ('on', True))},
               matched=evaluate(data))
    for ob in ('box_1', 'box_2'):
        out[f'matched_{ob}'] = evaluate([d for d in data if d['obstacle'] == ob], perm=False)
    edges = [-1., .15, .20, .25, .30, .35, .40, 2.]
    rows = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        row = dict(low_cm=round(100 * lo), high_cm=round(100 * hi))
        for n, c in (('off', False), ('on', True)):
            sel = [(d['n'] >= 3)[(d['mean'] >= lo) & (d['mean'] < hi)] for d in data if d['on'] == c]
            x = np.concatenate(sel)
            row.update({f'{n}_frames': len(x), f'{n}_carries': sum(len(s) > 0 for s in sel),
                        f'{n}_collision': float(x.mean()) if len(x) else np.nan, f'{n}_carries_with': sum(s.any() for s in sel)})
            boot = []
            for _ in range(2000):
                y = np.concatenate([sel[i] for i in RNG.integers(0, len(sel), len(sel))])
                if len(y):
                    boot.append(y.mean())
            row[f'{n}_low'], row[f'{n}_high'] = (float(v) for v in np.percentile(boot, [2.5, 97.5]))
        rows.append(row)
    out['bins'] = rows
    sens = []
    for name, kw in (('main', {}), ('2.5 cm bins', dict(width=.025)), ('10 cm bins', dict(width=.10)), ('lower hand', dict(height='low')),
                     ('1 point', dict(points=1)), ('10 points', dict(points=10)), ('unclipped commands', dict(unclipped=True)),
                     ('hand speed in strata', dict(speed=True))):
        r = evaluate(data, boot=1000, perm=name in ('main', 'lower hand', 'unclipped commands'), **kw)
        sens.append(dict(variant=name, **{k: (v if not isinstance(v, list) else '/'.join(f'{x:.4f}' for x in v)) for k, v in r.items()}))
        print(f"{name:22s} off {100 * r['off']:5.1f} %  on {100 * r['on']:4.1f} %  difference {100 * r['difference']:5.1f} "
              f"[{100 * r['difference_ci'][0]:.1f}, {100 * r['difference_ci'][1]:.1f}]  p {r.get('p_two_sided', float('nan')):.5f}")
    for path, table in ((OUT / 'matched_bins.csv', rows), (OUT / 'sensitivity.csv', sens)):
        keys = list(dict.fromkeys(k for r in table for k in r))
        with open(path, 'w', newline='') as f:
            w = csv.DictWriter(f, keys)
            w.writeheader()
            w.writerows(table)
    (OUT / 'matched.json').write_text(json.dumps(out, indent=1, default=float) + '\n')
    write_provenance(OUT, step='a9 run', params=dict(points=3, width=.05), runs=[r for r in catalog.RUNS if r.kept and r.experiment == 'E3'])
    print(json.dumps({k: v for k, v in out.items() if k != 'bins'}, indent=1, default=float))
    for r in rows:
        print(r)


if __name__ == '__main__':
    main()
