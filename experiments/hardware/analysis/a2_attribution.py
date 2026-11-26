#!/usr/bin/env python3
"""A2. Failure attribution, speed envelope, CBF-guard timeline (docs/fabric-analysis-procedure.md §8 A2, §6.4, §7).
`fabric_run.sh paper a2 <step>`:

  tables     per-update tables for every closed-loop run (metrics.updates, cached) and run_summary.csv: share of
             commanded updates in each state (M5-M12, M17, M21), hand and robot speed, follow lag; at v_act 0.005, 0.01,
             0.02 m/s and d_face 0.005, 0.01, 0.02 m; firstpass_check.csv against the 24 Nov values
  episodes   episodes of lost clearance (real clearance from depth below the margin, or contact) per §6.4, their
             signals over [start - tau, end], and the §7 class (primary, in order) with all applicable labels:
             episodes.csv, class_summary.csv (counts, durations and share of commanded time per class and condition,
             for both class columns: primary_strict = the quoted counts, primary = the loose rule; publication names)
  speed      speed-clearance curve: real clearance against the hand speed over the preceding tau, logistic fit of
             "below the margin" on speed, the speed at 50 % with a run-level bootstrap; speed_clearance.pdf
  timeline   one representative episode per class: twin and real clearance, CBF/guard/wall bands, hand speed

The offline re-solve of the CBF with the box faces as hard constraints (A2 step 4) needs the CBF rows, which the log
does not keep; it is not done here (see README).
"""
import argparse
import csv
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'a2'
FIRSTPASS = catalog.WORK.parent / 'firstpass_2026-11-24'
CLASS_ORDER = ['input_loss', 'no_solution', 'reach_limited', 'avoidable_latency_speed', 'avoidable_twin_error',
               'unexplained']
# Names for publication tables (audit of 25 Nov): the classes are associations in the logs, not causes or proofs.
# Strict no_solution (relaxation while the guard opposed the CBF or a wall clipped its correction) is evidence level
# 'log_consistent' of docs/fabric-moment-review-protocol.md: it does not rule out another feasible command.
PUBLICATION_NAME = dict(input_loss='input loss associated', no_solution='relaxation with another limit',
                        reach_limited='workspace clipping associated',
                        avoidable_latency_speed='speed or acceleration associated',
                        avoidable_twin_error='measured/twin clearance disagreement', unexplained='unexplained')
SHARE = .25          # a signal "acts" in an episode window when it holds in at least this share of its updates
SHARE_SENS = (.1, .25, .5)


def runs_all():
    return catalog.closed_loop()


def twin_contact_updates(run, t):
    s = hwdata.status_log(run, keys=('virtual_collision',))
    if not len(s['t']):
        return np.zeros(len(t), bool)
    i, ok = metrics.nearest(s['t'], t + hwdata.delay_sec(run), 1.)
    return ok & (np.nan_to_num(s['virtual_collision'][i]) > .5)


# ------------------------------------------------------------------------------------------------ tables
def summary_one(args):
    rid, v_act, d_face = args
    run = catalog.BY_ID[rid]
    p = replace(metrics.P, v_act=v_act, d_face=d_face)
    s = metrics.run_summary(run, p)
    u = metrics.updates(run, p)
    cm = u['commanded']
    m21 = twin_contact_updates(run, u['t'])
    s.update(v_act=v_act, d_face=d_face, twin_contact=float(m21[cm].mean()) if cm.any() else np.nan,
             span_full_all_updates=float(u['m12'].mean()), span_full_window=float(u['m12'][u['window']].mean())
             if u['window'].any() else np.nan,
             experiment=run.experiment, obstacle=run.obstacle, cbf=run.cbf, guard=run.guard, distortion=run.distortion,
             phase=run.phase, n_window=int(u['window'].sum()),
             grip_missing_enabled=float(u['missing'][hwdata.cbf(run)['enabled']].mean()),   # first-pass definition
             twin_contact_all_updates=float(m21.mean()))
    return s


def tables(a):
    runs = runs_all() if not a.firstpass else catalog.FIRST_PASS
    jobs = [(r.id, v, d) for r in runs for v, d in ((.01, .01),) + (((.005, .01), (.02, .01), (.01, .005), (.01, .02))
                                                                  if a.sensitivity else ())]
    # bag extraction first (one process per run, cached), then the summaries
    with ProcessPoolExecutor(a.workers) as pool:
        list(pool.map(_prepare, [r.id for r in runs]))
        rows = list(pool.map(summary_one, jobs))
    OUT.mkdir(parents=True, exist_ok=True)
    write_csv(OUT / ('run_summary.csv' if not a.firstpass else 'run_summary_firstpass_set.csv'), rows)
    main_rows = [r for r in rows if r['v_act'] == .01 and r['d_face'] == .01]
    firstpass_check(main_rows)
    aggregate(main_rows)
    write_provenance(OUT, step='a2 tables', params=metrics.P.to_dict() | dict(sensitivity=a.sensitivity), runs=runs)


def _prepare(rid):
    run = catalog.BY_ID[rid]
    hwdata.bag(run)
    metrics.frames(run)
    return rid


def med_range(x, pct=True):
    x = np.array([v for v in x if v is not None and np.isfinite(v)], float)
    if not len(x):
        return 'n/a'
    f = 100 if pct else 1
    return f'{f * np.median(x):.1f} ({f * x.min():.1f}-{f * x.max():.1f}), n={len(x)}'


def aggregate(rows):
    e3on = [r for r in rows if r['experiment'] == 'E3' and r['cbf']]
    e3off = [r for r in rows if r['experiment'] == 'E3' and not r['cbf']]
    on = [r for r in rows if r['cbf']]
    g = lambda rs, k: [r[k] for r in rs]   # noqa: E731
    lines = {
        'CBF active, E3 CBF on (M5)': med_range(g(e3on, 'cbf_active')),
        'Guard active, E3 CBF on / off (M7, the guard\'s own change)': med_range(g(e3on, 'guard_active')) + ' / ' + med_range(g(e3off, 'guard_active')),
        'Any change after the CBF, E3 CBF on / off (first-pass M7: guard + speed cap)': med_range(g(e3on, 'post_cbf_change')) + ' / ' + med_range(g(e3off, 'post_cbf_change')),
        'CBF asked for more than the 0.15 m/s cap (M24), CBF-on runs': med_range(g(on, 'speed_capped')),
        'Conflict, E3 CBF on (M9)': med_range(g(e3on, 'conflict')),
        'No solution with guard or wall, CBF-on runs': med_range(g(on, 'no_solution_limited'))
        + f"; present in {sum(r['no_solution_limited'] > 0 for r in on)} of {len(on)}",
        'No solution (M6), CBF-on runs': med_range(g(on, 'no_solution')),
        'Wall clip, E3 CBF on / off (M10)': med_range(g(e3on, 'wall_clip')) + ' / ' + med_range(g(e3off, 'wall_clip')),
        'At a face, E3 CBF on (M11)': med_range(g(e3on, 'at_face')),
        'Span at full length, commanded (M12): E4 guard off / CBF-on guard-on / E3 CBF off': ' / '.join(
            med_range(g([r for r in rows if c(r)], 'span_full')) for c in (
                lambda r: r['experiment'] == 'E4' and not r['guard'], lambda r: r['cbf'] and r['guard'],
                lambda r: r['experiment'] == 'E3' and not r['cbf'])),
        'Span at full length, all updates (M12)': ' / '.join(
            med_range(g([r for r in rows if c(r)], 'span_full_all_updates')) for c in (
                lambda r: r['experiment'] == 'E4' and not r['guard'], lambda r: r['cbf'] and r['guard'],
                lambda r: r['experiment'] == 'E3' and not r['cbf'])),
        'Twin contact (M21), CBF-on runs': med_range(g(on, 'twin_contact'))
        + f"; in {sum(r['twin_contact'] > 0 for r in on)} of {len(on)}",
        'Grip missing, E3 (M17), deadman window': med_range(g([r for r in rows if r['experiment'] == 'E3'], 'grip_missing')),
        'Grip missing, E3, all enabled time (first-pass definition)': med_range(
            g([r for r in rows if r['experiment'] == 'E3'], 'grip_missing_enabled')),
        'Twin contact (M21), CBF-on runs, all updates': med_range(g(on, 'twin_contact_all_updates'))
        + f"; in {sum(r['twin_contact_all_updates'] > 0 for r in on)} of {len(on)}",
        'Hand speed p50 (cm/s)': med_range(g(rows, 'hand_p50')),
        'Hand speed p95 (cm/s)': med_range(g(rows, 'hand_p95')),
        'Hand above 15 cm/s': med_range(g(rows, 'hand_above_cap')),
        'Robot speed p95 (cm/s)': med_range(g(rows, 'robot_p95')),
        'Follow lag (s), both sides': med_range(g(rows, 'lag_blue') + g(rows, 'lag_silver'), pct=False),
    }
    (OUT / 'aggregate.json').write_text(json.dumps(lines, indent=1))
    for k, v in lines.items():
        print(f'{k:80s} {v}')


def firstpass_check(rows):
    """Per run: this script's values next to the first pass's (conflict.json, walls.json, speeds.json)."""
    fp = {}
    for name in ('conflict', 'walls', 'speeds'):
        path = FIRSTPASS / f'{name}.json'
        if path.exists():
            for d in json.loads(path.read_text()):
                fp.setdefault(d['run'], {}).update({f'fp_{k}': v for k, v in d.items() if k not in ('run', 'cbf', 'guard', 'd')})
    out = []
    for r in rows:
        f = fp.get(r['run'].split('/')[1], {})
        out.append(dict(run=r['run'], label=r['label'], updates=r['updates'], fp_n=f.get('fp_n'),
                        cbf_active=r['cbf_active'], fp_cbf_act=f.get('fp_cbf_act'),
                        guard_active=r['guard_active'], fp_guard_act=f.get('fp_guard_act'),
                        conflict=r['conflict'], fp_conflict=f.get('fp_conflict'),
                        wall_clip=r['wall_clip'], fp_wall=f.get('fp_wall'), at_face=r['at_face'], fp_face=f.get('fp_face'),
                        hand_p95=r['hand_p95'], fp_h95=f.get('fp_h95'), robot_p95=r['robot_p95'], fp_r95=f.get('fp_r95'),
                        lag=r['lag_blue'], fp_lag=(f.get('fp_lag') or [None])[0]))
    write_csv(OUT / 'firstpass_check.csv', out)
    for k, fk in (('cbf_active', 'fp_cbf_act'), ('guard_active', 'fp_guard_act'), ('conflict', 'fp_conflict'),
                  ('wall_clip', 'fp_wall'), ('at_face', 'fp_face'), ('hand_p95', 'fp_h95'), ('robot_p95', 'fp_r95')):
        d = np.array([o[k] - o[fk] for o in out if o[fk] is not None and o[k] is not None and np.isfinite(o[k])])
        if len(d):
            print(f'first-pass check {k:13s}: this - first pass median {np.median(d):+.3f}, max |d| {np.abs(d).max():.3f} '
                  f'(n={len(d)})')


# ------------------------------------------------------------------------------------------------ episodes
def episodes_one(args):
    rid, tau, share = args
    run = catalog.BY_ID[rid]
    u = metrics.updates(run)
    fr = metrics.frames(run)
    margin = hwdata.margin(run)
    t = u['t']
    win = u['window']
    m21 = twin_contact_updates(run, t)
    # events on depth frames inside the commanded window: real clearance below the margin, or contact (M2 >= 3)
    fw = fr['window'] & np.isfinite(fr['real_clear'])
    ev = fw & ((fr['real_clear'] < margin) | (np.nan_to_num(fr['inside_n']) >= 3))
    eps = []
    idx = np.flatnonzero(ev)
    if len(idx):
        cur = [idx[0]]
        for i in idx[1:]:
            if fr['t'][i] - fr['t'][cur[-1]] <= metrics.P.merge_gap:
                cur.append(i)
            else:
                eps.append(cur)
                cur = [i]
        eps.append(cur)
    out = []
    g, speed, vel = metrics.corner_speeds(run)
    acc = np.linalg.norm(np.gradient(vel, 1 / metrics.P.rate, axis=0), axis=2)
    _, cap = hwdata.boxes(run)[1:]
    for k, e in enumerate(eps):
        t0, t1 = fr['t'][e[0]], fr['t'][e[-1]]
        sel = win & (t >= t0 - tau) & (t <= t1)          # CBF updates in [start - tau, end] (twin time = physical)
        n = int(sel.sum())
        if n == 0:
            continue
        sh = lambda m: float(m[sel].mean())   # noqa: E731
        gs = (g >= t0 - tau) & (g <= t1)
        hs = speed[gs][:, 2:]
        ha = acc[gs][:, 2:]
        rs = speed[gs][:, :2]
        real = fr['real_clear'][e]
        sig = dict(
            run=run.id, label=run.label, experiment=run.experiment, obstacle=run.obstacle, cbf=run.cbf, guard=run.guard,
            distortion=run.distortion, phase=run.phase, episode=k, start=round(float(t0), 3), end=round(float(t1), 3),
            duration_s=round(float(t1 - t0), 3), frames=len(e), real_min_m=round(float(np.nanmin(real)), 4),
            contact_m2=int((np.nan_to_num(fr['inside_n'][e]) >= 3).sum()), updates=n,
            m5=sh(u['m5']), m6=sh(u['m6']), m7=sh(u['m7']), m8=sh(u['m8']), m9=sh(u['m9']), m10=sh(u['m10']),
            m6_and_limit=sh(u['m6'] & (u['m7'] | u['m8'] | u['m10'])), m17=sh(u['missing']),
            m10c=sh(u['m10c']), m6_and_limit_strict=sh(u['m6'] & (u['m9'] | u['m8'] | u['m10c'])),
            m24=sh(u['m24']), m7_post=sh(u['m7_post']),
            m21=sh(m21), twin_min_m=float(np.nanmin(u['twin_clear'][sel])) if n else np.nan,
            twin_kept_margin=bool(np.nanmin(u['twin_clear'][sel]) >= margin) if n else False,
            hand_speed_p95=float(np.nanpercentile(hs, 95)) if np.isfinite(hs).any() else np.nan,
            hand_acc_p95=float(np.nanpercentile(ha, 95)) if np.isfinite(ha).any() else np.nan,
            robot_speed_p95=float(np.nanpercentile(rs, 95)) if np.isfinite(rs).any() else np.nan,
            faces=json.dumps(sorted({metrics.FACES[i] for i in np.flatnonzero(u['m10_faces'][sel].any(0))})))
        sig.update(classify(sig, share, cap))
        strict = classify(dict(sig, m7=sig['m9'], m10=sig['m10c']), share, cap)   # guard opposing, wall against the CBF
        sig.update(primary_strict=strict['primary'], labels_strict=strict['labels'])
        out.append(sig)
    return out


def classify(s, share, cap=.15, acc_bound=.3):
    labels = []
    if s['m17'] >= .5:
        labels.append('input_loss')
    guard = max(s['m7'], s['m8'])
    if s['m6'] >= share and (guard >= share or s['m10'] >= share):
        labels.append('no_solution')
    if s['m10'] >= share and guard < share:
        labels.append('reach_limited')
    fast = (s['hand_speed_p95'] > cap) or (s['hand_acc_p95'] > acc_bound) or (s.get('m24', 0) >= share)
    if s['m6'] >= share and guard < share and s['m10'] < share and fast:
        labels.append('avoidable_latency_speed')
    if s['m6'] < share and s['twin_kept_margin']:
        labels.append('avoidable_twin_error')
    primary = next((c for c in CLASS_ORDER if c in labels), 'unexplained')
    return dict(primary=primary, labels='|'.join(labels) if labels else 'unexplained')


def episodes(a):
    runs = [r for r in runs_all() if r.cbf]
    rows = []
    for share in SHARE_SENS:
        with ProcessPoolExecutor(a.workers) as pool:
            for out in pool.map(episodes_one, [(r.id, a.tau, share) for r in runs]):
                for o in out:
                    o['share_threshold'] = share
                    rows.append(o)
    main = [r for r in rows if r['share_threshold'] == SHARE]
    write_csv(OUT / 'episodes.csv', main)
    write_csv(OUT / 'episodes_share_sensitivity.csv', rows)
    # class summary per condition group
    groups = {'E3 box_1 CBF on': lambda r: r['experiment'] == 'E3' and r['obstacle'] == 'box_1',
              'E3 box_2 CBF on': lambda r: r['experiment'] == 'E3' and r['obstacle'] == 'box_2',
              'E4 guard on': lambda r: r['experiment'] == 'E4' and r['guard'],
              'E4 guard off': lambda r: r['experiment'] == 'E4' and not r['guard'],
              'E5': lambda r: r['experiment'] == 'E5', 'all CBF on': lambda r: True}
    summ = []
    commanded_s = {r.id: float(metrics.updates(r)['commanded'].sum() / 15.) for r in runs}
    for column in ('primary_strict', 'primary'):          # strict = the counts the plan quotes (216/37/26/15/6/1)
        for gname, f in groups.items():
            sel = [r for r in main if f(r)]
            gruns = [r for r in runs if f(dict(experiment=r.experiment, obstacle=r.obstacle, guard=r.guard))]
            tot = sum(commanded_s[r.id] for r in gruns)
            for c in CLASS_ORDER:
                cs = [r for r in sel if r[column] == c]
                summ.append(dict(classification_column=column, group=gname, runs=len(gruns), commanded_s=round(tot, 1),
                                 cls=c, publication_name=PUBLICATION_NAME[c], episodes=len(cs),
                                 duration_s=round(sum(r['duration_s'] for r in cs), 2),
                                 share_of_episodes=round(len(cs) / max(len(sel), 1), 3),
                                 share_of_commanded_time=round(sum(r['duration_s'] for r in cs) / max(tot, 1e-9), 4),
                                 with_contact=sum(r['contact_m2'] > 0 for r in cs)))
    write_csv(OUT / 'class_summary.csv', summ)
    for s in summ:
        if s['classification_column'] == 'primary_strict' and (s['group'] == 'all CBF on' or s['episodes']):
            print(f"{s['group']:18s} {s['cls']:26s} {s['episodes']:4d} episodes, {s['duration_s']:7.1f} s "
                  f"({100 * s['share_of_commanded_time']:.1f} % of commanded time), {s['with_contact']} with M2 contact")
    from collections import Counter
    for share in SHARE_SENS:
        sel = [r for r in rows if r['share_threshold'] == share]
        print(f'share threshold {share}: ' + ', '.join(f'{k} {v}' for k, v in Counter(r['primary'] for r in sel).most_common()))
        print(f'   strict (guard opposing the CBF, wall against the CBF correction): '
              + ', '.join(f'{k} {v}' for k, v in Counter(r['primary_strict'] for r in sel).most_common()))
    contact = [r for r in main if r['contact_m2'] > 0]
    print(f'episodes with M2 contact: {len(contact)}; primary ' + str(Counter(r['primary'] for r in contact))
          + '; strict ' + str(Counter(r['primary_strict'] for r in contact)))
    write_provenance(OUT, step='a2 episodes', params=dict(tau=a.tau, share=SHARE, share_sensitivity=SHARE_SENS,
                     merge_gap=metrics.P.merge_gap, v_act=metrics.P.v_act), runs=runs)


# ------------------------------------------------------------------------------------------------ speed-clearance
def speed_points(rid, tau):
    """Per depth frame in the commanded window: max hand speed, max downward hand speed and max approach rate of the
    twin's clearance (-d clearance/dt, CBF log smoothed over 0.2 s) over the preceding tau; real and twin clearance."""
    import warnings
    run = catalog.BY_ID[rid]
    fr = metrics.frames(run)
    g, speed, vel = metrics.corner_speeds(run)
    fw = fr['window'] & np.isfinite(fr['real_clear'])
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        hs = np.nanmax(speed[:, 2:], axis=1)                 # the faster hand
        down = np.nanmax(-vel[:, 2:, 2], axis=1)              # the faster downward hand
    c = hwdata.cbf(run)
    ok = np.isfinite(c['clear'])
    ct, cc = c['t'][ok], c['clear'][ok]
    k = 3
    rate = np.full(len(ct), np.nan)
    if len(ct) > 2 * k:
        rate[k:-k] = -(cc[2 * k:] - cc[:-2 * k]) / np.maximum(ct[2 * k:] - ct[:-2 * k], 1e-3)
    out = []
    for j in np.flatnonzero(fw):
        t = fr['t'][j]
        sel = (g >= t - tau) & (g <= t)
        sc = (ct >= t - tau) & (ct <= t)
        if sel.sum() < 3 or not np.isfinite(hs[sel]).any():
            continue
        out.append((float(np.nanmax(hs[sel])), float(fr['real_clear'][j]), float(fr['twin_clear'][j]),
                    float(np.nanmax(down[sel])) if np.isfinite(down[sel]).any() else np.nan,
                    float(np.nanmax(rate[sc])) if np.isfinite(rate[sc]).any() else np.nan))
    return rid, np.array(out).reshape(-1, 5)


def logistic_fit(x, y):
    from scipy.optimize import minimize
    def nll(b):
        z = b[0] + b[1] * x
        return np.sum(np.logaddexp(0, z) - y * z)
    b = minimize(nll, [0., 1.], method='Nelder-Mead', options=dict(xatol=1e-6, fatol=1e-8, maxiter=4000)).x
    return b, (-b[0] / b[1] if b[1] > 0 else np.nan)


def speed(a):
    runs = [r for r in runs_all() if r.cbf]
    with ProcessPoolExecutor(a.workers) as pool:
        pts = dict(pool.map(speed_points, [r.id for r in runs], [a.tau] * len(runs)))
    margin = .095
    X = np.concatenate([pts[r.id][:, 0] for r in runs])
    Y = np.concatenate([(pts[r.id][:, 1] < margin).astype(float) for r in runs])
    b, v50 = logistic_fit(X, Y)
    rng = np.random.default_rng(0)
    boots = []
    ids = [r.id for r in runs]
    for _ in range(a.boot):
        pick = rng.choice(len(ids), len(ids))
        xb = np.concatenate([pts[ids[i]][:, 0] for i in pick])
        yb = np.concatenate([(pts[ids[i]][:, 1] < margin).astype(float) for i in pick])
        boots.append(logistic_fit(xb, yb)[1])
    boots = np.array(boots)
    # binned curve
    bins = np.arange(0, .65, .05)
    curve = []
    for lo, hi in zip(bins[:-1], bins[1:]):
        m = (X >= lo) & (X < hi)
        if m.sum() >= 20:
            reals = np.concatenate([pts[r.id][(pts[r.id][:, 0] >= lo) & (pts[r.id][:, 0] < hi), 1] for r in runs])
            curve.append(dict(speed_lo=lo, speed_hi=hi, frames=int(m.sum()), below_margin=float(Y[m].mean()),
                              real_p5_m=float(np.percentile(reals, 5)), real_median_m=float(np.median(reals))))
    extra = {}
    for col, name, bins_ in ((3, 'downward_hand_speed', np.arange(-.1, .45, .05)), (4, 'twin_clearance_approach_rate',
                             np.arange(-.2, .45, .05))):
        xs = np.concatenate([pts[r.id][:, col] for r in runs])
        cur = []
        for lo, hi in zip(bins_[:-1], bins_[1:]):
            m = np.isfinite(xs) & (xs >= lo) & (xs < hi)
            if m.sum() >= 20:
                cur.append(dict(lo=round(lo, 2), hi=round(hi, 2), frames=int(m.sum()), below_margin=float(Y[m].mean())))
        okx = np.isfinite(xs)
        bx, v50x = logistic_fit(xs[okx], Y[okx])
        extra[name] = dict(curve=cur, logistic=dict(b0=bx[0], b1=bx[1]), speed_50pct_mps=v50x)
        print(f'{name}: logistic slope {bx[1]:+.2f}, 50 % at {v50x}')
        for cc_ in cur:
            print(f"  {cc_['lo']:+.2f}..{cc_['hi']:+.2f} m/s: {cc_['frames']:5d} frames, below margin {100 * cc_['below_margin']:5.1f} %")
    res = dict(tau_s=a.tau, other_predictors=extra, margin_m=margin, frames=int(len(X)), runs=len(runs), logistic=dict(b0=b[0], b1=b[1]),
               speed_50pct_mps=v50, speed_50pct_ci95=[float(np.nanpercentile(boots, 2.5)), float(np.nanpercentile(boots, 97.5))],
               first_order_estimate_mps='(margin - twin error) / latency ~ 0.08', curve=curve,
               base_rate_below_margin=float(Y.mean()))
    (OUT / 'speed_clearance.json').write_text(json.dumps(res, indent=1, default=float))
    print(json.dumps({k: v for k, v in res.items() if k not in ('curve', 'other_predictors')}, indent=1, default=float))
    for c in curve:
        print(f"  hand speed {c['speed_lo']:.2f}-{c['speed_hi']:.2f} m/s: {c['frames']:5d} frames, below margin "
              f"{100 * c['below_margin']:5.1f} %, real p5 {100 * c['real_p5_m']:5.1f} cm")
    figure_speed(pts, runs, res)
    write_provenance(OUT, step='a2 speed', params=dict(tau=a.tau, boot=a.boot, margin=margin), runs=runs)


def figure_speed(pts, runs, res):
    sys.path.insert(0, str(catalog.REPO / 'experiments/sim_eval/analysis'))
    import plotstyle as ps
    import matplotlib.pyplot as plt
    ps.setup()
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(ps.DOUBLE_COLUMN, 2.5))
    for k, (name, f) in enumerate((('box_1', lambda r: r.obstacle == 'box_1'), ('box_2', lambda r: r.obstacle == 'box_2'),
                                   ('e4_box_1', lambda r: r.obstacle == 'e4_box_1'))):
        P = np.concatenate([pts[r.id] for r in runs if f(r)] or [np.zeros((0, 3))])
        if len(P):
            ax.scatter(100 * P[:, 0], 100 * P[:, 1], s=1.5, alpha=.25, color=ps.SERIES[k], label=name, rasterized=True)
    ax.axhline(9.5, color=ps.INK2, lw=.8, ls='--')
    ax.axhline(0, color=ps.INK, lw=.6)
    ax.axvline(15, color=ps.MUTED, lw=.6, ls=':')
    ax.set_xlabel(f"max hand speed over the preceding {res['tau_s']} s (cm/s)")
    ax.set_ylabel('real clearance to the capsule (cm)')
    ax.set_xlim(0, 70)
    ax.set_ylim(-20, 40)
    ax.legend(markerscale=6, loc='upper right')
    c = res['curve']
    xs = [100 * (x['speed_lo'] + x['speed_hi']) / 2 for x in c]
    ax2.plot(xs, [100 * x['below_margin'] for x in c], marker='o', color=ps.SERIES[0], label='observed (binned)')
    v = np.linspace(0, .65, 100)
    b0, b1 = res['logistic']['b0'], res['logistic']['b1']
    ax2.plot(100 * v, 100 / (1 + np.exp(-(b0 + b1 * v))), color=ps.SERIES[1], label='logistic fit')
    ax2.axvline(15, color=ps.MUTED, lw=.6, ls=':')
    ax2.set_xlabel('max hand speed (cm/s)')
    ax2.set_ylabel('frames below the 9.5 cm margin (%)')
    ax2.legend(loc='upper left')
    fig.tight_layout()
    for ext in ('pdf', 'png'):
        fig.savefig(OUT / f'speed_clearance.{ext}', dpi=200)


# ------------------------------------------------------------------------------------------------ timelines
def timeline(a):
    """One representative episode per strict class (the one with the median duration; contact preferred for no
    solution): clearances, layer bands and hand speed over [start - 3 s, end + 3 s]."""
    sys.path.insert(0, str(catalog.REPO / 'experiments/sim_eval/analysis'))
    import plotstyle as ps
    import matplotlib.pyplot as plt
    ps.setup()
    eps = list(csv.DictReader(open(OUT / 'episodes.csv')))
    chosen = {}
    for c in CLASS_ORDER:
        sel = [e for e in eps if e['primary_strict'] == c]
        if c == 'no_solution':
            sel = [e for e in sel if int(e['contact_m2']) > 0] or sel
        if sel:
            sel.sort(key=lambda e: float(e['duration_s']))
            chosen[c] = sel[len(sel) // 2]
    for c, e in chosen.items():
        run = catalog.BY_ID[e['run']]
        u = metrics.updates(run)
        fr = metrics.frames(run)
        g, speed, vel = metrics.corner_speeds(run)
        t0, t1 = float(e['start']) - 3, float(e['end']) + 3
        su = (u['t'] >= t0) & (u['t'] <= t1)
        sf = fr['window'] & (fr['t'] >= t0) & (fr['t'] <= t1)
        sg = (g >= t0) & (g <= t1)
        fig, (ax, axb, axs) = plt.subplots(3, 1, figsize=(ps.SINGLE_COLUMN, 3.4), sharex=True,
                                          gridspec_kw=dict(height_ratios=[2.2, 1, 1]))
        ref = float(e['start'])
        ax.plot(u['t'][su] - ref, 100 * u['twin_clear'][su], color=ps.SERIES[0], lw=1, label='twin clearance')
        ax.scatter(fr['t'][sf] - ref, 100 * fr['real_clear'][sf], s=3, color=ps.SERIES[1], label='real (depth)', zorder=3)
        ins = sf & (np.nan_to_num(fr['inside_n']) >= 3)
        if ins.any():
            ax.scatter(fr['t'][ins] - ref, 100 * fr['real_clear'][ins], s=8, marker='x', color=ps.SERIES[7], label='depth inside box')
        ax.axhline(100 * hwdata.margin(run), color=ps.INK2, lw=.7, ls='--')
        ax.axhline(0, color=ps.INK, lw=.5)
        ax.axvspan(0, float(e['end']) - ref, color=ps.GRID, alpha=.6, lw=0)
        ax.set_ylabel('clearance (cm)')
        ax.legend(fontsize=5.5, loc='upper right')
        ax.set_title(f"{c.replace('_', ' ')}: {run.label}, {run.name}", fontsize=7)
        bands = [('CBF active', 'm5'), ('no solution', 'm6'), ('guard', 'm7'), ('wall vs CBF', 'm10c'), ('speed cap', 'm24')]
        for k, (name, key) in enumerate(bands):
            m = u[key][su]
            axb.fill_between(u['t'][su] - ref, k + .1, k + .9, where=m, step='mid', color=ps.SERIES[k], lw=0)
        axb.set_yticks(np.arange(len(bands)) + .5, [b[0] for b in bands], fontsize=5.5)
        axb.set_ylim(0, len(bands))
        axs.plot(g[sg] - ref, 100 * np.nanmax(speed[sg][:, 2:], axis=1), color=ps.SERIES[2], lw=.8, label='hand speed (max)')
        axs.plot(g[sg] - ref, 100 * np.nanmax(speed[sg][:, :2], axis=1), color=ps.SERIES[6], lw=.8, label='robot speed (max)')
        axs.axhline(15, color=ps.MUTED, lw=.6, ls=':')
        axs.set_ylabel('cm/s')
        axs.set_xlabel('s from episode start')
        axs.legend(fontsize=5.5, loc='upper right')
        fig.tight_layout()
        for ext in ('pdf', 'png'):
            fig.savefig(OUT / f'timeline_{c}.{ext}', dpi=200)
        plt.close(fig)
        print(f"{c}: {run.id} episode {e['episode']} ({e['duration_s']} s, contact frames {e['contact_m2']})")
    write_provenance(OUT, step='a2 timeline', params=dict(chosen={c: (e['run'], e['episode']) for c, e in chosen.items()}))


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
    ap.add_argument('step', choices=['tables', 'episodes', 'speed', 'timeline'])
    ap.add_argument('--workers', type=int, default=6)
    ap.add_argument('--tau', type=float, default=metrics.P.tau)
    ap.add_argument('--boot', type=int, default=500)
    ap.add_argument('--sensitivity', action='store_true', help='also v_act 0.005/0.02 and d_face 0.005/0.02')
    ap.add_argument('--firstpass', action='store_true', help='the first pass run set (49 runs) instead of the catalogue')
    a = ap.parse_args()
    dict(tables=tables, episodes=episodes, speed=speed, timeline=timeline)[a.step](a)


if __name__ == '__main__':
    main()
