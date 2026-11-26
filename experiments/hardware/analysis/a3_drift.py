#!/usr/bin/env python3
"""A3. Drift of the twin-reality gap, and whether depth sees it online (docs/fabric-analysis-procedure.md §8 A3).
`fabric_run.sh paper a3 <step>`:

  series     per depth frame M3 (frame median, both cameras) and M3c against time since the last fit, per run
             (WORK/a3/residual_<run>.npz) and drift.pdf (run medians against minutes since the fit)
  drift      theta_drift = p95 of |per-frame M3 median| in the first 60 s of commanded motion after each fit (the first kept
             run after it); drift episodes (M18: whole-sheet median beyond theta for longer than T_drift) and disconnected
             corners (M19: the residual near one robot corner beyond theta while the rest is not), T_drift 1, 2, 5 s,
             r_corner 0.10/0.15/0.20 m: drift_episodes.csv
  gap        the primary test (3): M4 (real - twin clearance, run median) against M3 and M3c (run medians), Pearson and
             Spearman with a run-level bootstrap; the first-pass set (49 runs) and the frozen catalogue; cross-camera
             (residual from one camera, gap from the other); per-frame correlation with a run bootstrap as support;
             gap_vs_residual.pdf
  conformal  empirical frame-quantile offset (no conformal guarantee): the 95th percentile of (twin - real clearance)
             on box_1 frames; frame and whole-run coverage on box_2, E4 and E5; run-level split-conformal check (one
             max score per run: finite 95 % bound needs >= 19 runs); conditional on M3c (bins)
  trend      does the twin's error grow after a fit? Run-median M3 (from `series`) against minutes since the fit the
             twin used, for runs whose cell is the fit itself (E3/E4 on the E1 fit, E5 after-runs; not E5 before-runs,
             whose cell was distorted on purpose): Spearman per block (fit x obstacle / experiment) with a Monte-Carlo
             permutation p; pooled; stratified by block (n-weighted mean of the within-block Spearman, minutes permuted
             within blocks, so differences between blocks do not count); the runs within EARLY_MIN of their fit.
             Within a block, time since the fit and run order coincide and cannot be separated: trend.json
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
import metrics  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'a3'
WORK = catalog.WORK / 'a3'


def frame_table(run):
    fr = metrics.frames(run)
    w = fr['window']
    return dict(t=fr['t'][w], cam=fr['camera'][w], m3=fr['m3_median'][w], m3c=fr['m3c_0.15'][w],
                real=fr['real_clear'][w], twin=fr['twin_clear'][w], since_fit=(fr['t'][w] - catalog.fit_time(run.fit)) / 60.
                if run.fit else np.full(w.sum(), np.nan),
                **{k: fr[k][w] for k in fr if k.startswith('m19_')})


def series(a):
    WORK.mkdir(parents=True, exist_ok=True)
    rows = []
    for r in catalog.closed_loop():
        ft = frame_table(r)
        np.savez(WORK / f"residual_{r.id.replace('/', '_')}.npz", **ft)
        rows.append(dict(run=r.id, label=r.label, fit=r.fit, minutes_since_fit=float(np.nanmedian(ft['since_fit'])),
                         m3_median_mm=1e3 * float(np.nanmedian(ft['m3'])), m3c_median_mm=1e3 * float(np.nanmedian(ft['m3c'])),
                         m3_iqr_mm=1e3 * float(np.subtract(*np.nanpercentile(ft['m3'], [75, 25]))),
                         m4_median_m=float(np.nanmedian(ft['real'] - ft['twin'])), frames=int(len(ft['t']))))
    write_csv(OUT / 'run_residuals.csv', rows)
    figure_drift(rows)
    write_provenance(OUT, step='a3 series', runs=catalog.closed_loop())
    for x in rows:
        print(f"{x['run']:18s} {x['label']:22s} {x['minutes_since_fit']:6.1f} min  M3 {x['m3_median_mm']:+6.1f}  "
              f"M3c {x['m3c_median_mm']:+6.1f}  M4 {100 * x['m4_median_m']:+5.1f} cm")


def figure_drift(rows):
    sys.path.insert(0, str(catalog.REPO / 'experiments/sim_eval/analysis'))
    import plotstyle as ps
    import matplotlib.pyplot as plt
    ps.setup()
    fig, ax = plt.subplots(figsize=(ps.SINGLE_COLUMN, 2.4))
    groups = {}
    for r in rows:
        run = catalog.BY_ID[r['run']]
        groups.setdefault(run.fit, []).append(r)
    for k, (fit, rs) in enumerate(sorted(groups.items())):
        rs = sorted(rs, key=lambda x: x['minutes_since_fit'])
        ax.plot([x['minutes_since_fit'] for x in rs], [x['m3_median_mm'] for x in rs], marker=ps.MARKERS[k % 8], ms=3,
                lw=.8, color=ps.SERIES[k % 8], label=fit.replace('warmup_1_1_', 'fit '))
    ax.axhline(0, color=ps.INK, lw=.5)
    ax.set_xscale('symlog', linthresh=10)
    ax.set_xlabel('minutes since the fit the twin used')
    ax.set_ylabel('twin − depth, run median (mm)')
    ax.legend(fontsize=5.5, ncol=2)
    fig.tight_layout()
    for ext in ('pdf', 'png'):
        fig.savefig(OUT / f'drift.{ext}', dpi=200)


# ------------------------------------------------------------------------------------------------ drift episodes
def first_after_fit():
    """The first kept closed-loop run after each fit (whose first 60 s define theta_drift)."""
    out = {}
    for r in sorted(catalog.closed_loop(), key=lambda r: r.start):
        if r.fit and r.fit not in out and r.start > catalog.fit_time(r.fit):
            out[r.fit] = r
    return out


def drift(a):
    firsts = first_after_fit()
    vals = []
    for fit, r in firsts.items():
        ft = frame_table(r)
        sel = ft['t'] <= ft['t'][0] + 60 if len(ft['t']) else []
        vals.append(np.abs(ft['m3'][sel]))
    theta = float(np.nanpercentile(np.concatenate(vals), 95))
    theta_e3 = None
    if catalog.E1FIT in firsts:
        ft = frame_table(firsts[catalog.E1FIT])
        theta_e3 = float(np.nanpercentile(np.abs(ft['m3'][ft['t'] <= ft['t'][0] + 60]), 95))
    rows = []
    for r in catalog.closed_loop():
        ft = frame_table(r)
        for T in (1., 2., 5.):
            for kind, key in [('drift', 'm3')] + [(f'corner_{c}_{rc:.2f}', f'm19_{c}_{rc:.2f}') for c in ('blue', 'silver')
                                                   for rc in metrics.P.r_corner]:
                x = ft[key]
                bad = np.abs(x) > theta
                if kind != 'drift':
                    rest = ft[key.replace('m19_', 'm19_rest_')]
                    bad &= np.abs(rest) <= theta
                eps = runs_of(ft['t'], bad, metrics.P.merge_gap)
                eps = [(s, e) for s, e in eps if e - s >= T]
                rows.append(dict(run=r.id, label=r.label, kind=kind, T_drift_s=T, episodes=len(eps),
                                 seconds=round(sum(e - s for s, e in eps), 2),
                                 share=round(sum(e - s for s, e in eps) / max(ft['t'][-1] - ft['t'][0], 1e-9), 4)
                                 if len(ft['t']) else 0.))
    write_csv(OUT / 'drift_episodes.csv', rows)
    summary = dict(theta_drift_mm=1e3 * theta, theta_from=[r.id for r in firsts.values()],
                   theta_e3_only_mm=None if theta_e3 is None else 1e3 * theta_e3)
    for T in (1., 2., 5.):
        for kind in ('drift', 'corner_blue_0.15', 'corner_silver_0.15'):
            sel = [x for x in rows if x['T_drift_s'] == T and x['kind'] == kind]
            summary[f'{kind} T={T:g}s'] = dict(runs_with=sum(x['episodes'] > 0 for x in sel), runs=len(sel),
                                               median_share=float(np.median([x['share'] for x in sel])))
    (OUT / 'drift_summary.json').write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))
    write_provenance(OUT, step='a3 drift', params=dict(theta_drift_mm=1e3 * theta, merge_gap=metrics.P.merge_gap,
                     r_corner=metrics.P.r_corner))


def runs_of(t, mask, gap):
    out, start, last = [], None, None
    for ti, m in zip(t, mask):
        if m:
            if start is None:
                start = ti
            elif ti - last > gap:
                out.append((start, last))
                start = ti
            last = ti
    if start is not None:
        out.append((start, last))
    return out


# ------------------------------------------------------------------------------------------------ gap vs residual
def corr_boot(x, y, n=5000, seed=0):
    from scipy.stats import pearsonr, spearmanr
    x, y = np.asarray(x, float), np.asarray(y, float)
    ok = np.isfinite(x) & np.isfinite(y)
    x, y = x[ok], y[ok]
    rng = np.random.default_rng(seed)
    rs, slopes = [], []
    for _ in range(n):
        i = rng.integers(0, len(x), len(x))
        if np.std(x[i]) > 0:
            rs.append(np.corrcoef(x[i], y[i])[0, 1])
            slopes.append(np.polyfit(x[i], y[i], 1)[0])
    sl, ic = np.polyfit(x, y, 1)
    return dict(n=int(len(x)), pearson=float(pearsonr(x, y)[0]), pearson_p=float(pearsonr(x, y)[1]),
                spearman=float(spearmanr(x, y).correlation), slope=float(sl), intercept=float(ic),
                pearson_ci95=[float(np.percentile(rs, 2.5)), float(np.percentile(rs, 97.5))],
                slope_ci95=[float(np.percentile(slopes, 2.5)), float(np.percentile(slopes, 97.5))])


def gap(a):
    out = {}
    # (1) first-pass definition: audit.json run values (twin-depth median averaged over the two cameras, mm; M4 = the
    # moving-window real-minus-twin median, m) on the first-pass set
    def audit_xy(runs):
        xs, ys = [], []
        for r in runs:
            au = json.loads((r.folder / 'audit.json').read_text())
            tv = au.get('twin_vs_depth', {})
            mv = au.get('clearance_moving', {})
            m = [tv[c]['median_mm'] for c in ('0', '1') if tv.get(c)]
            if m and mv.get('real_minus_twin_median_m') is not None:
                xs.append(np.mean(m))
                ys.append(100 * mv['real_minus_twin_median_m'])
        return xs, ys
    x, y = audit_xy(catalog.FIRST_PASS)
    out['first_pass_definition_first_pass_set'] = dict(corr_boot(x, y), x='twin-depth median (mm)', y='real-twin (cm)')
    x, y = audit_xy(catalog.closed_loop())
    out['first_pass_definition_catalogue'] = dict(corr_boot(x, y), x='twin-depth median (mm)', y='real-twin (cm)')
    # (2) this script's frames (commanded window, bag deadman): run medians of M3, M3c and M4
    rows = []
    for r in catalog.closed_loop():
        ft = frame_table(r)
        rows.append(dict(run=r.id, m3=1e3 * np.nanmedian(ft['m3']), m3c=1e3 * np.nanmedian(ft['m3c']),
                         m4=100 * np.nanmedian(ft['real'] - ft['twin'])))
    out['run_medians_M4_vs_M3'] = dict(corr_boot([q['m3'] for q in rows], [q['m4'] for q in rows]), x='M3 mm', y='M4 cm')
    out['run_medians_M4_vs_M3c'] = dict(corr_boot([q['m3c'] for q in rows], [q['m4'] for q in rows]), x='M3c mm', y='M4 cm')
    # (2b) cross-camera: residual from one camera's frames, clearance gap from the other camera's frames (audit of
    # 25 Nov). Removes the shared depth frame, not the shared world registration, obstacle model or twin state.
    xc = []
    for r in catalog.closed_loop():
        ft = frame_table(r)
        row = dict(run=r.id, experiment=r.experiment)
        for cam in (0, 1):
            k = ft['cam'] == cam
            row[f'm3_cam{cam}'] = 1e3 * np.nanmedian(ft['m3'][k]) if k.any() else np.nan
            row[f'm4_cam{cam}'] = 100 * np.nanmedian((ft['real'] - ft['twin'])[k]) if k.any() else np.nan
        xc.append(row)
    for a_, b_ in ((0, 1), (1, 0)):
        for name, sel in (('all', xc), ('E3', [q for q in xc if q['experiment'] == 'E3'])):
            pts = [(q[f'm3_cam{a_}'], q[f'm4_cam{b_}']) for q in sel
                   if np.isfinite(q[f'm3_cam{a_}']) and np.isfinite(q[f'm4_cam{b_}'])]
            if len(pts) >= 5:
                out[f'cross_camera_M3cam{a_}_vs_M4cam{b_}_{name}'] = dict(corr_boot(*map(list, zip(*pts))),
                                                                       x=f'M3 camera {a_} mm', y=f'M4 camera {b_} cm')
    write_csv(OUT / 'gap_cross_camera.csv', xc)
    # (3) per frame, pooled, with a run-level bootstrap (supporting)
    X, Y, C, R = [], [], [], []
    for k, r in enumerate(catalog.closed_loop()):
        ft = frame_table(r)
        ok = np.isfinite(ft['m3']) & np.isfinite(ft['real']) & np.isfinite(ft['twin'])
        X.append(ft['m3'][ok] * 1e3)
        C.append(ft['m3c'][ok] * 1e3)
        Y.append((ft['real'] - ft['twin'])[ok] * 100)
        R.append(np.full(ok.sum(), k))
    X, Y, C, R = map(np.concatenate, (X, Y, C, R))
    rng = np.random.default_rng(1)
    ids = np.unique(R)
    rs = []
    for _ in range(500):
        pick = rng.choice(ids, len(ids))
        sel = np.concatenate([np.flatnonzero(R == i) for i in pick])
        rs.append(np.corrcoef(X[sel], Y[sel])[0, 1])
    okc = np.isfinite(C)
    out['per_frame_M4_vs_M3'] = dict(n=int(len(X)), pearson=float(np.corrcoef(X, Y)[0, 1]),
                                     ci95_run_bootstrap=[float(np.percentile(rs, 2.5)), float(np.percentile(rs, 97.5))])
    out['per_frame_M4_vs_M3c'] = dict(n=int(okc.sum()), pearson=float(np.corrcoef(C[okc], Y[okc])[0, 1]))
    write_csv(OUT / 'gap_run_medians.csv', rows)
    (OUT / 'gap_vs_residual.json').write_text(json.dumps(out, indent=1))
    for k, v in out.items():
        print(f"{k:42s} n={v['n']:5d} r={v['pearson']:+.2f}" + (f" CI {np.round(v.get('pearson_ci95', v.get('ci95_run_bootstrap', [np.nan] * 2)), 2).tolist()}"
                                                              ) + (f" slope {v['slope']:.2f} CI {np.round(v['slope_ci95'], 2).tolist()} rho {v['spearman']:+.2f}" if 'slope' in v else ''))
    figure_gap(rows)
    write_provenance(OUT, step='a3 gap', runs=catalog.closed_loop())


def figure_gap(rows):
    sys.path.insert(0, str(catalog.REPO / 'experiments/sim_eval/analysis'))
    import plotstyle as ps
    import matplotlib.pyplot as plt
    ps.setup()
    fig, ax = plt.subplots(figsize=(ps.SINGLE_COLUMN, 2.5))
    for k, (name, f) in enumerate((('E3 box_1', lambda r: r.experiment == 'E3' and r.obstacle == 'box_1'),
                                   ('E3 box_2', lambda r: r.experiment == 'E3' and r.obstacle == 'box_2'),
                                   ('E4', lambda r: r.experiment == 'E4'), ('E5', lambda r: r.experiment == 'E5'))):
        sel = [q for q in rows if f(catalog.BY_ID[q['run']])]
        ax.scatter([q['m3'] for q in sel], [q['m4'] for q in sel], s=10, marker=ps.MARKERS[k], color=ps.SERIES[k], label=name)
    x = np.array([q['m3'] for q in rows])
    y = np.array([q['m4'] for q in rows])
    ok = np.isfinite(x) & np.isfinite(y)
    sl, ic = np.polyfit(x[ok], y[ok], 1)
    xx = np.linspace(x[ok].min(), x[ok].max(), 10)
    ax.plot(xx, sl * xx + ic, color=ps.INK2, lw=.8)
    ax.axhline(0, color=ps.MUTED, lw=.5)
    ax.axvline(0, color=ps.MUTED, lw=.5)
    ax.set_xlabel('twin − depth, run median (mm)')
    ax.set_ylabel('real − twin clearance, run median (cm)')
    ax.legend(fontsize=6)
    fig.tight_layout()
    for ext in ('pdf', 'png'):
        fig.savefig(OUT / f'gap_vs_residual.{ext}', dpi=200)


# ------------------------------------------------------------------------------------------------ conformal
def conformal(a):
    """Empirical frame-quantile offset (the historical "split-conformal margin"), its frame and run coverage, and the
    run-level split-conformal check. Frames within a run are dependent and obstacles differ, so the frame quantile is
    an empirical offset with no conformal or closed-loop guarantee (audit of 25 Nov)."""
    def gaps(runs, per_run=False):
        g, c = [], []
        for r in runs:
            ft = frame_table(r)
            ok = np.isfinite(ft['real']) & np.isfinite(ft['twin'])
            g.append((ft['twin'] - ft['real'])[ok])
            c.append(ft['m3c'][ok])
        if per_run:
            return g
        return (np.concatenate(g), np.concatenate(c)) if g else (np.zeros(0), np.zeros(0))
    train = [r for r in catalog.closed_loop() if r.experiment == 'E3' and r.obstacle == 'box_1']
    tests = {'E3 box_2': [r for r in catalog.closed_loop() if r.experiment == 'E3' and r.obstacle == 'box_2'],
             'E4': [r for r in catalog.closed_loop() if r.experiment == 'E4'],
             'E5': [r for r in catalog.closed_loop() if r.experiment == 'E5']}
    gt, ct = gaps(train)
    n = len(gt)
    q = float(np.quantile(gt, min(1., np.ceil((n + 1) * .95) / n)))
    # run-level split conformal: one score per run (its maximum gap); the 95 % bound is the ceil((n+1)*0.95)-th
    # smallest score, infinite when that rank exceeds n (n < 19)
    run_max = np.sort([float(g.max()) for g in gaps(train, per_run=True) if len(g)])
    rank = int(np.ceil((len(run_max) + 1) * .95))
    res = dict(method='empirical_frame_quantile', formal_conformal_guarantee=False, train='E3 box_1 (CBF on and off)',
               train_runs=len(train), train_frames=n, margin_add_m=q,
               note='Empirical offset only: no distribution-free or closed-loop guarantee. Frames are dependent within a '
                    'run and obstacles differ between train and test; coverage on other obstacles and days is '
                    'exploratory. Frame coverage weights long runs more; run coverage = every frame of the run covered.',
               run_level_split_conformal=dict(scores='max (twin - real clearance) per training run',
                                              calibration_runs=len(run_max), rank_needed=rank,
                                              bound_95_m=float(run_max[rank - 1]) if rank <= len(run_max) else None,
                                              finite=rank <= len(run_max), runs_needed_for_finite_bound=19,
                                              rank_90=int(np.ceil((len(run_max) + 1) * .90)),
                                              bound_90_illustrative_m=float(run_max[int(np.ceil((len(run_max) + 1) * .90)) - 1])
                                              if int(np.ceil((len(run_max) + 1) * .90)) <= len(run_max) else None))
    for name, runs in tests.items():
        g, c = gaps(runs)
        per = [x for x in gaps(runs, per_run=True) if len(x)]
        res[f'coverage {name}'] = dict(frames=int(len(g)), frame_coverage=float((g <= q).mean()), runs=len(per),
                                       runs_fully_covered=int(sum((x <= q).all() for x in per)),
                                       run_coverage_median=float(np.median([(x <= q).mean() for x in per])))
    # conditional on M3c: quantile per M3c bin (training), coverage on test with the bin's quantile
    edges = np.nanpercentile(ct, [0, 25, 50, 75, 100])
    cond = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        m = np.isfinite(ct) & (ct >= lo) & (ct <= hi)
        if m.sum() > 50:
            k = m.sum()
            cond.append(dict(m3c_lo_mm=1e3 * lo, m3c_hi_mm=1e3 * hi, frames=int(k),
                             margin_add_m=float(np.quantile(gt[m], min(1., np.ceil((k + 1) * .95) / k)))))
    res['conditional_on_M3c'] = cond
    for name, runs in tests.items():
        g, c = gaps(runs)
        cov = []
        for b in cond:
            m = np.isfinite(c) & (c >= b['m3c_lo_mm'] / 1e3) & (c <= b['m3c_hi_mm'] / 1e3)
            if m.any():
                cov.append(((g[m] <= b['margin_add_m']).sum(), m.sum()))
        if cov:
            res[f'conditional coverage {name}'] = float(sum(x for x, _ in cov) / sum(y for _, y in cov))
    (OUT / 'conformal.json').write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))
    write_provenance(OUT, step='a3 conformal', runs=train + sum(tests.values(), []))


# ------------------------------------------------------------------------------------------------ per-run refit
SPREAD_M, HOLD_S = .02, 3.


def still_window(run):
    """The last 3 s window before the first command in which both hands stay within SPREAD_M (p95) of their median
    (glove jitter is 1-2 cm, so a speed threshold finds none): (a, b) seconds from the first grip record, or None."""
    t, q = hwdata.corners(run)
    c = hwdata.cbf(run)
    on = c['t'][c['enabled']][0]
    g, qs = hwdata.resample(t, q, 10.)
    best = None
    for i in np.flatnonzero(g < on - HOLD_S):
        j = np.flatnonzero((g >= g[i]) & (g <= g[i] + HOLD_S))
        h = qs[j][:, 2:]
        if len(j) < 28 or not np.isfinite(h).all():
            continue
        if np.percentile(np.linalg.norm(h - np.median(h, 0), axis=2), 95) < SPREAD_M:
            best = (g[i] - t[0], g[i] + HOLD_S - t[0])
    return best


def refit(a):
    import subprocess
    import yaml
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import a4_warmup
    out_dir = WORK / 'refit'
    out_dir.mkdir(parents=True, exist_ok=True)
    rows = []
    for r in catalog.closed_loop():
        win = still_window(r)
        if win is None:
            rows.append(dict(run=r.id, label=r.label, still_window=None))
            continue
        res_path = r.folder / 'a3_refit/result.json'
        if not res_path.exists() or a.force:
            s = yaml.safe_load((r.folder / 'cell/twin.yaml').read_text())['sheet']
            cmd = [str(catalog.REPO / 'scripts/hw/fabric_run.sh'), 'static-fit', str(r.folder), '--config',
                   str(r.folder / 'cell/twin.yaml'), '--window', f'held:{win[0]:.2f}:{win[1]:.2f}', '--override',
                   f"cells_x={s['cells_x']}", f"cells_y={s['cells_y']}", f"substeps={s['substeps']}",
                   f"iterations={s['iterations']}", '--tag', 'a3_refit', '--stretch-range', '-0.01', '0.01']
            print('$', ' '.join(cmd), flush=True)
            subprocess.run(cmd, check=False)
        if not res_path.exists():
            rows.append(dict(run=r.id, label=r.label, still_window=list(win), error='static-fit failed'))
            continue
        fit = json.loads(res_path.read_text())['grips']
        zero = {n: 0. for n in a4_warmup.GRIP_NAMES}
        refit_off = {n: float(fit['values'].get(n, 0.)) for n in a4_warmup.GRIP_NAMES}
        cfg = str(r.folder / 'cell/twin.yaml')
        a4_warmup.replay_one((r.id, [('asrun', cfg, True, False, zero), ('refit', cfg, True, False, refit_off)]), 2, 64,
                             out_dir=out_dir, live_check=False)
        d = json.loads((out_dir / f"{r.id.replace('/', '_')}.json").read_text())
        rows.append(dict(run=r.id, label=r.label, still_window=list(win), grip_cost_start_mm=fit['start_cost_mm'],
                         grip_cost_mm=fit['cost_mm'], **{f'{k}_cm': round(100 * v, 2) for k, v in refit_off.items()},
                         **{f'{h}_{k}': d[h][k] for h in ('asrun', 'refit') for k in ('median_mm', 'p95_abs_mm', 'rms_tanh50_mm')}))
    write_csv(OUT / 'refit.csv', rows)
    done = [x for x in rows if 'refit_rms_tanh50_mm' in x]
    if len(done) >= 3:
        from scipy.stats import wilcoxon
        res = {}
        for k in ('rms_tanh50_mm', 'p95_abs_mm'):
            dlt = np.array([x[f'refit_{k}'] - x[f'asrun_{k}'] for x in done])
            res[k] = dict(n=len(dlt), median=float(np.median(dlt)), improved=int((dlt < 0).sum()), p=float(wilcoxon(dlt).pvalue))
        dm = np.array([abs(x['refit_median_mm']) - abs(x['asrun_median_mm']) for x in done])
        res['abs_median_mm'] = dict(n=len(dm), median=float(np.median(dm)), improved=int((dm < 0).sum()), p=float(wilcoxon(dm).pvalue))
        res['runs_with_still_window'] = f"{sum(x.get('still_window') is not None for x in rows)} of {len(rows)}"
        (OUT / 'refit_tests.json').write_text(json.dumps(res, indent=1))
        print(json.dumps(res, indent=1))
    write_provenance(OUT, step='a3 refit', params=dict(spread_m=SPREAD_M, hold_s=HOLD_S), runs=catalog.closed_loop())


# ------------------------------------------------------------------------------------------------ trend after a fit
TREND_PERMUTATIONS = 100000
EARLY_MIN = 10.


def _ranks(x):
    from scipy.stats import rankdata
    return rankdata(x)


def _spearman_null(x, y, n, rng):
    """Observed Spearman and its permutation null (x permuted, n draws), vectorised on ranks."""
    rx, ry = _ranks(x), _ranks(y)
    rx, ry = rx - rx.mean(), ry - ry.mean()
    obs = float(rx @ ry / np.sqrt((rx @ rx) * (ry @ ry)))
    perm = rng.permuted(np.tile(rx, (n, 1)), axis=1)
    return obs, perm @ ry / np.sqrt((rx @ rx) * (ry @ ry))


def trend_test(groups, n=TREND_PERMUTATIONS, seed=0):
    """groups: [(minutes, m3)] with >= 3 runs each. Returns the n-weighted mean within-group Spearman and its two-sided
    Monte-Carlo p (minutes permuted within each group)."""
    rng = np.random.default_rng(seed)
    gs = [(np.asarray(x, float), np.asarray(y, float)) for x, y in groups if len(x) >= 3]
    if not gs:
        return dict(n=0, spearman=None, p=None)
    w = np.array([len(x) for x, _ in gs], float)
    obs, null = 0., np.zeros(n)
    for (x, y), wi in zip(gs, w):
        o, nl = _spearman_null(x, y, n, rng)
        obs += wi * o
        null += wi * nl
    obs, null = obs / w.sum(), null / w.sum()
    p = (1 + np.sum(np.abs(null) >= abs(obs) - 1e-12)) / (n + 1)
    return dict(n=int(w.sum()), groups=len(gs), spearman=round(obs, 3), p=float(f'{p:.3g}'), permutations=n)


def trend(a):
    path = OUT / 'run_residuals.csv'
    if not path.exists():
        sys.exit('run `paper a3 series` first')
    rows = list(csv.DictReader(open(path)))
    blocks = {}
    for x in rows:
        r = catalog.BY_ID[x['run']]
        if not r.fit or (r.experiment == 'E5' and r.phase != 'after'):
            continue          # E5 before-runs: the cell was distorted on purpose, so the fit's age says nothing
        key = f"{r.fit}: {r.experiment}" + (f" {r.obstacle}" if r.experiment == 'E3' else '')
        blocks.setdefault(key, []).append((float(x['minutes_since_fit']), float(x['m3_median_mm']), r.id))
    res = dict(meaning='run-median twin - depth (M3, mm; negative = twin above the sheet) against minutes since the '
                       'fit the twin used; a negative Spearman = the twin moves above the sheet as the fit ages',
               caveat='within a block, time since the fit and run order coincide; the stratified test removes '
                      'differences between blocks (obstacle, condition, fit), not order effects inside a block',
               blocks={})
    for key, v in sorted(blocks.items()):
        v.sort()
        t = trend_test([([m for m, _, _ in v], [e for _, e, _ in v])])
        res['blocks'][key] = dict(runs=len(v), minutes=[round(v[0][0], 1), round(v[-1][0], 1)],
                                  m3_median_mm=[round(e, 1) for _, e, _ in v], spearman=t['spearman'], p=t['p'])
    e1 = [k for k in blocks if k.startswith(catalog.E1FIT)]
    pooled = [p for k in e1 for p in blocks[k]]
    res['E1 fit, E3 + E4 pooled'] = trend_test([([m for m, _, _ in pooled], [e for _, e, _ in pooled])])
    res['E1 fit, E3 + E4 stratified by block'] = trend_test([([m for m, _, _ in blocks[k]], [e for _, e, _ in blocks[k]])
                                                             for k in e1])
    e5 = [k for k in blocks if not k.startswith(catalog.E1FIT)]
    res['E5 after-runs stratified by fit'] = trend_test([([m for m, _, _ in blocks[k]], [e for _, e, _ in blocks[k]])
                                                         for k in e5])
    early = sorted((m, e, rid) for v in blocks.values() for m, e, rid in v if m <= EARLY_MIN)
    res[f'runs within {EARLY_MIN:g} min of their fit'] = dict(
        runs=len(early), m3_median_mm_range=[round(min(e for _, e, _ in early), 1), round(max(e for _, e, _ in early), 1)]
        if early else None, list=[dict(run=rid, minutes=round(m, 1), m3_median_mm=round(e, 1)) for m, e, rid in early])
    (OUT / 'trend.json').write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))
    write_provenance(OUT, step='a3 trend', params=dict(permutations=TREND_PERMUTATIONS, early_min=EARLY_MIN, seed=0),
                     runs=catalog.closed_loop())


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
    ap.add_argument('step', choices=['series', 'drift', 'gap', 'conformal', 'refit', 'trend'])
    ap.add_argument('--force', action='store_true')
    a = ap.parse_args()
    dict(series=series, drift=drift, gap=gap, conformal=conformal, refit=refit, trend=trend)[a.step](a)


if __name__ == '__main__':
    main()
