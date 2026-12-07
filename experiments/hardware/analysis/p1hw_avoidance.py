#!/usr/bin/env python3
"""Paper 1, H1: hardware obstacle avoidance with the workspace-limit moments left out (paper1/PLAN.md, 4 Dec 2026).
`fabric_run.sh paper p1hw run` (CPU, cached metrics).

Author decision (4 Dec): a moment in which a workspace limit changed a robot command counts as if the robot were switched off. It
is not scored at all, in either condition. A depth frame is dropped when the limit clipped either robot's command (M10) at any
filter update in the W seconds before it (main W = 0.5 s: 0.15 s command response + 0.33 s horizon), or at the update nearest to
it (W = 0, as A9's 'unclipped commands').

  matched    A9's comparison (E3, filter on 9 / off 9, collision = >= 3 depth points inside the obstacle, 5 cm hand-height bins per
             box, Mantel-Haenszel, carry bootstrap, exact permutation) on the kept frames, for W = 0, 0.25, 0.5, 1, 2 s, with A9's
             sensitivity variants at the main W; the same for 'below the desired clearance' (real clearance < 9.5 cm)
  cost       on the kept frames: robot grasp height above the hands, command change |u - u0| of the filter, real clearance p5
  episodes   all filter-on carries (E3, E4 over-pull, E5 distorted twins) and the E3 filter-off carries: collision frames on
             kept frames, merged when < 0.5 s apart; duration, condition, twin overestimate (> desired clearance), hands above
             the 0.15 m/s robot cap
Outputs: results/paper/p1hw/{summary.json, sensitivity.csv, bins.csv, episodes.csv}.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import a9_matched as a9  # noqa: E402
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'p1hw'
W_MAIN, W_ALL = .5, (0., .25, .5, 1., 2.)
DESIRED = .095
CAP = .15


MODES = ('reached', 'clipped')


def limit(u, mode):
    """Per update: 'reached' = a robot within 1 cm of a face of its box (M11) with its command clipped outward through that face
    (M10): the end effector is at the limit (the author's definition, main); 'clipped' = the wall law slowed any command (M10),
    which starts several cm before the face (stricter)."""
    return (u['m10_faces'] & u['m11_faces']).any(1) if mode == 'reached' else u['m10'].astype(bool)


def excluded(t, u, w, mode='reached'):
    """Frames t dropped for the workspace limit: the limit at the nearest update (<= 0.1 s), or at any update in [t - w, t]."""
    hit = limit(u, mode)
    k, kok = metrics.nearest(u['t'], t, .1)
    out = np.where(kok, hit[k], False).astype(bool)
    if w > 0:
        ct = np.sort(u['t'][hit])
        if len(ct):
            i = np.searchsorted(ct, t, side='right')
            last = np.where(i > 0, ct[np.maximum(i - 1, 0)], -np.inf)
            out |= (t - last) <= w
    return out


def carry(r):
    f, u, b = metrics.frames(r), metrics.updates(r), hwdata.bag(r)
    top = float(hwdata.obstacle(r)['prism']['top'])
    w = f['window'].astype(bool) & hwdata.in_intervals(f['t'], hwdata.deadman_intervals(r))
    h, ok = b['hands'], np.isfinite(b['hands']).all((1, 2))
    ht, z = b['hands_t'][ok], h[ok][:, :, 2] - top
    t = f['t'][w]
    near = np.abs(ht[np.clip(np.searchsorted(ht, t), 1, len(ht) - 1)] - t) < .25
    k, kok = metrics.nearest(u['t'], t, .1)
    g, speed, _ = metrics.corner_speeds(r)
    robot_z = np.where(kok[:, None], u['grip'][k][:, :, 2], np.nan) - top
    dcbf = np.where(kok[:, None], u['d_cbf'][k], np.nan)
    d = dict(run=r.id, name=r.name, experiment=r.experiment, label=r.label, on=bool(r.cbf), obstacle=r.obstacle,
             t=t, n=f['inside_n'][w], mean=np.interp(t, ht, z.mean(1)), low=np.interp(t, ht, z.min(1)),
             clear=f['real_clear'][w], twin=f['twin_clear'][w], speed=metrics.interp_rows(g, speed, t)[:, 2:].max(1),
             robot=np.nanmean(robot_z, 1), dcbf=np.nanmax(dcbf, 1), near=near)
    d['excl'] = {(mo, wv): excluded(t, u, wv, mo) for mo in MODES for wv in W_ALL}
    return d


def keep(d, w, extra=None, mode='reached'):
    m = d['near'] & ~d['excl'][(mode, w)]
    if extra is not None:
        m &= extra
    out = {k: (v[m] if isinstance(v, np.ndarray) and len(v) == len(m) else v) for k, v in d.items() if k != 'excl'}
    out['clipped'] = np.zeros(int(m.sum()), bool)
    return out


def as_below(data):
    """A9 counts n >= points; turn 'below the desired clearance' into that form."""
    return [dict(d, n=np.where(np.nan_to_num(d['clear'], nan=9.) < DESIRED, 10, 0)) for d in data]


def episodes(d, w):
    m = ~d['excl'][('reached', w)]
    hit = (d['n'] >= 3) & m
    t = d['t']
    idx = np.flatnonzero(hit)
    out, start = [], None
    for j, i in enumerate(idx):
        if start is None:
            start, last, members = i, i, [i]
        elif t[i] - t[last] <= metrics.P.merge_gap:
            last = i
            members.append(i)
        else:
            out.append(members)
            start, last, members = i, i, [i]
    if start is not None:
        out.append(members)
    rows = []
    for mem in out:
        mem = np.asarray(mem)
        over = d['twin'][mem] - d['clear'][mem]
        rows.append(dict(run=d['run'], experiment=d['experiment'], label=d['label'], filter_on=d['on'], t0=float(t[mem[0]]),
                         duration_s=float(t[mem[-1]] - t[mem[0]] + 1 / 15), frames=int(len(mem)),
                         max_points_inside=int(np.nanmax(d['n'][mem])),
                         twin_over_cm=float(100 * np.nanmax(over)) if np.isfinite(over).any() else np.nan,
                         twin_over_desired=bool(np.nanmax(over) > DESIRED) if np.isfinite(over).any() else False,
                         hands_fast=bool(np.nanmax(d['speed'][mem]) > CAP) if np.isfinite(d['speed'][mem]).any() else False))
    return rows


def run(_a):
    OUT.mkdir(parents=True, exist_ok=True)
    e3 = [carry(r) for r in catalog.RUNS if r.kept and r.experiment == 'E3']
    out = dict(definition=dict(main_w_s=W_MAIN, collision='>= 3 depth points inside the obstacle', desired_clearance_m=DESIRED,
                               exclusion='reached (main): a robot at a face of its workspace box with its command clipped outward through it, at the nearest update or within W s before the frame; clipped (stricter): any clip of a command'))
    frames = {}
    for mo, w in ((mo, w) for mo in MODES for w in W_ALL):
        kept = [keep(d, w, mode=mo) for d in e3]
        key = f'{mo} {w}'
        frames[key] = {c: dict(kept=int(sum(len(k['n']) for k in kept if k['on'] == on)),
                                  all=int(sum(d['near'].sum() for d in e3 if d['on'] == on))) for c, on in (('off', False), ('on', True))}
        raw = {c: float(np.concatenate([k['n'] >= 3 for k in kept if k['on'] == on]).mean()) for c, on in (('off', False), ('on', True))}
        res = a9.evaluate(kept, boot=2000, perm=(w == W_MAIN))
        below = a9.evaluate(as_below(kept), boot=2000, perm=False)
        out.setdefault('by_w', {})[key] = dict(frames=frames[key], raw=raw, matched=res, below_desired=below)
        print(f"{mo:8s} W {w:4.2f} s  kept off {frames[key]['off']['kept']}/{frames[key]['off']['all']}  on {frames[key]['on']['kept']}/"
              f"{frames[key]['on']['all']}  raw {100 * raw['off']:5.1f} / {100 * raw['on']:4.1f} %  matched {100 * res['off']:5.1f} / "
              f"{100 * res['on']:4.1f} % diff {100 * res['difference']:4.1f} [{100 * res['difference_ci'][0]:.1f}, {100 * res['difference_ci'][1]:.1f}]"
              f"  p {res.get('p_two_sided', float('nan')):.5f}  below desired {100 * below['off']:4.1f} / {100 * below['on']:4.1f} %", flush=True)
    main = [keep(d, W_MAIN) for d in e3]
    for ob in ('box_1', 'box_2'):
        out[f'matched_{ob}'] = a9.evaluate([d for d in main if d['obstacle'] == ob], boot=2000, perm=False)
    sens = []
    for name, kw in (('main', {}), ('2.5 cm bins', dict(width=.025)), ('10 cm bins', dict(width=.10)), ('lower hand', dict(height='low')),
                     ('1 point', dict(points=1)), ('10 points', dict(points=10)), ('hand speed in strata', dict(speed=True))):
        r_ = a9.evaluate(main, boot=1000, perm=name in ('lower hand',), **kw)
        sens.append(dict(variant=name, off=r_['off'], on=r_['on'], difference=r_['difference'], ci_low=r_['difference_ci'][0],
                         ci_high=r_['difference_ci'][1], p=r_.get('p_two_sided', '')))
    # cost of filtering, kept frames
    cost = {}
    for c, on in (('off', False), ('on', True)):
        x = [k for k in main if k['on'] == on]
        cc = np.concatenate
        cost[c] = dict(robot_above_obstacle_cm_median=float(100 * np.nanmedian(cc([k['robot'] for k in x]))),
                       hands_above_obstacle_cm_median=float(100 * np.nanmedian(cc([k['mean'] for k in x]))),
                       robot_minus_hands_cm_median=float(100 * np.nanmedian(cc([k['robot'] - k['mean'] for k in x]))),
                       real_clearance_p5_cm=float(100 * np.nanpercentile(cc([k['clear'] for k in x]), 5)),
                       command_change_cm_s_mean=float(100 * np.nanmean(cc([k['dcbf'] for k in x]))))
    out['cost'] = cost
    # height bins for the figure (kept frames)
    edges = [-1., .15, .20, .25, .30, .35, .40, 2.]
    rng = np.random.default_rng(0)
    bins = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        row = dict(low_cm=round(100 * lo), high_cm=round(100 * hi))
        for c, on in (('off', False), ('on', True)):
            sel = [(k['n'] >= 3)[(k['mean'] >= lo) & (k['mean'] < hi)] for k in main if k['on'] == on]
            x = np.concatenate(sel)
            row.update({f'{c}_frames': int(len(x)), f'{c}_carries': int(sum(len(s) > 0 for s in sel)),
                        f'{c}_collision': float(x.mean()) if len(x) else np.nan})
            bt = [np.concatenate([sel[i] for i in rng.integers(0, len(sel), len(sel))]) for _ in range(2000)]
            bt = [y.mean() for y in bt if len(y)]
            row[f'{c}_low'], row[f'{c}_high'] = (float(v) for v in np.percentile(bt, [2.5, 97.5])) if bt else (np.nan, np.nan)
        bins.append(row)
    out['bins'] = bins
    # episodes: every filter-on carry and the E3 filter-off carries
    eps = []
    for r in catalog.closed_loop():
        if r.cbf or r.experiment == 'E3':
            d = carry(r)
            eps += episodes(d, W_MAIN)
            out.setdefault('kept_minutes', {}).setdefault(f"{r.experiment}_{'on' if r.cbf else 'off'}", 0.)
            out['kept_minutes'][f"{r.experiment}_{'on' if r.cbf else 'off'}"] += float((~d['excl'][('reached', W_MAIN)]).sum() / 15 / 60)
    summ = {}
    for e in eps:
        key = f"{e['experiment']}_{'on' if e['filter_on'] else 'off'}"
        s = summ.setdefault(key, dict(episodes=0, seconds=0., twin_over_desired=0, hands_fast=0))
        s['episodes'] += 1
        s['seconds'] += e['duration_s']
        s['twin_over_desired'] += int(e['twin_over_desired'])
        s['hands_fast'] += int(e['hands_fast'])
    out['episodes'] = summ
    out['episodes_all_filter_on'] = dict(episodes=sum(v['episodes'] for k, v in summ.items() if k.endswith('_on')),
                                         twin_over_desired=sum(v['twin_over_desired'] for k, v in summ.items() if k.endswith('_on')),
                                         hands_fast=sum(v['hands_fast'] for k, v in summ.items() if k.endswith('_on')),
                                         carries=sum(1 for r in catalog.closed_loop() if r.cbf))
    for path, table in ((OUT / 'sensitivity.csv', sens), (OUT / 'bins.csv', bins), (OUT / 'episodes.csv', eps)):
        keys = list(dict.fromkeys(k for r_ in table for k in r_))
        with open(path, 'w', newline='') as fh:
            wr = csv.DictWriter(fh, keys)
            wr.writeheader()
            wr.writerows(table)
    (OUT / 'summary.json').write_text(json.dumps(out, indent=1, default=float) + '\n')
    write_provenance(OUT, step='p1hw run', params=dict(w_main=W_MAIN, w_all=W_ALL, desired=DESIRED, cap=CAP),
                     runs=[r for r in catalog.closed_loop() if r.cbf or r.experiment == 'E3'])
    print(json.dumps({k: v for k, v in out.items() if k not in ('bins', 'by_w')}, indent=1, default=float))
    for s in sens:
        print(s)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('step', choices=('run',))
    run(p.parse_args())
