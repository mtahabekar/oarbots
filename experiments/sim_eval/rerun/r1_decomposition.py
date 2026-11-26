#!/usr/bin/env python3
"""R1. Replay decomposition (study S3) with the hardware-era twin (docs/fabric-analysis-procedure.md §9.2).

`fabric_run.sh rerun r1 <step>`:

  prepare  link the 14 recorded identification datasets (sim_eval/id, read only) into rerun_2026-11/r1/<name>/ and
           write twin_r1.yaml: the recorded twin with point grips (one held particle per corner) and self-contact off,
           as on hardware; material and solver as recorded (28 x 28, 8 x 6; the plant's carbon-sheet nominal)
  fit      the calibration on each dataset (fabric_run.sh static-fit at fit-apply's numerics) with the grips held at
           their measurements (--no-grips): stretch on the still hold before the warm-up, then bending on the warm-up
           (these datasets have no person cues, so the bending stage uses the robots' 13-hold warm-up). Scored on the
           hardware's two cameras only (Blue wrist and overhead, FIT_CAMERAS=0,2). Writes <dataset>/fit_r1_nogrips/.
           User, 25 Nov: in simulation the grips are exact, so the calibration test fits only stretch and bending, never
           the grip points. The grip-fitted fits of the morning (<dataset>/fit_r1/) stay on the drive as a record and
           their replays in results_rerun/r1/replays_gripfit/; neither is reported.
  replay   offline replays (twin_replay.py, from plant truth at 12 s, recorded grips): correction off / estimator /
           oracle x nominal / fitted (fitcoef) / true coefficients; results_rerun/r1/replays/<name>.<condition>.npz
  table    the decomposition table and paired comparisons: results_rerun/r1/{replays.csv, decomposition.csv,
           summary.json}, with the 15-16 Nov S3 values (results/s3_replays.csv) beside them

The estimator analyses are the recorded ones (three cameras, 8 x 8): changing them needs an estimator replay of each
bag (run_obs.sh), not done here.
"""
import argparse
import csv
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402

OUT = common.RERUN / 'r1'
RES = common.RESULTS / 'r1'
LINK = ('twin.npz', 'twin.depth.npz', 'truth.npz', 'estimate.npz', 'twin.status.jsonl', 'manifest.json', 'twin.yaml')


def datasets():
    out = []
    for p in sorted((common.DATA / 'id').glob('id_*')):
        m = p / 'manifest.json'
        if m.exists() and json.loads(m.read_text()).get('exit_status') == 0:
            out.append(p)
    return out


def prepare(a):
    common.check_drive()
    for src in datasets():
        dst = OUT / src.name
        dst.mkdir(parents=True, exist_ok=True)
        for name in LINK:
            link = dst / name
            if not link.exists():
                link.symlink_to(src / name)
        common.hw_twin_config(src / 'twin.yaml', dst / 'twin_r1.yaml', limits=False,
                              sheet=dict(grip_insets_m=[0.0] * 4, self_collision=False),
                              comment='R1: recorded twin with point grips and self-contact off (hardware structure)')
        print('prepared', dst)
    common.write_provenance(RES, step='r1 prepare', datasets=datasets())


# stretch and bending only, grips held at their (exact) measurements (user, 25 Nov: no grip fit in simulation)
FITS = {'fit_r1_nogrips': ['--no-grips']}


def fit_one(d, tag='fit_r1_nogrips'):
    out = d / tag / 'result.json'
    if out.exists():
        return f'skip {d.name} {tag}'
    env = dict(os.environ, FIT_CAMERAS=common.HW_CAMERAS)
    cmd = [str(common.REPO / 'scripts/hw/fabric_run.sh'), 'static-fit', str(d), '--config', str(d / 'twin_r1.yaml'),
           '--override', 'cells_x=28', 'cells_y=28', 'substeps=8', 'iterations=6', '--tag', tag, '--bend',
           '--bend-window', 'warmup', '--stretch-range', '-1.5', '1.0', '--workers', str(a_workers), *FITS[tag]]
    started = time.time()
    with open(d / f'{tag}.log', 'w') as f:
        code = subprocess.call(cmd, stdout=f, stderr=subprocess.STDOUT, env=env)
    return f'{"ok" if code == 0 and out.exists() else f"FAILED({code})"} {d.name} {tag} {time.time() - started:.0f}s'


def fit(a):
    common.check_drive()
    global a_workers
    a_workers = a.workers
    for d in sorted(OUT.glob('id_*')):
        if a.filter in d.name:
            for tag in FITS:
                print(time.strftime('%H:%M:%S'), fit_one(d, tag), flush=True)
    common.write_provenance(RES / 'fits', step='r1 fit', params=dict(cameras=common.HW_CAMERAS, window='still:3',
                            bend_window='warmup', stretch_range=[-1.5, 1.0]), datasets=sorted(OUT.glob('id_*')))


def conditions(d):
    m = json.loads((d / 'manifest.json').read_text())
    true = (m['true_scales']['bend'], m['true_scales']['shear'])
    c = {'off_nominal': ('off', (1., 1.), None), 'est_nominal': ('estimator', (1., 1.), None),
         'oracle_nominal': ('oracle', (1., 1.), None), 'off_true': ('off', true, None),
         'est_true': ('estimator', true, None)}
    nogrips = d / 'fit_r1_nogrips' / 'result.json'     # fitted stretch and bending; grips stay at the measurements
    if nogrips.exists():
        c.update({'off_fitcoef': ('off', (1., 1.), nogrips), 'est_fitcoef': ('estimator', (1., 1.), nogrips),
                  'oracle_fitcoef': ('oracle', (1., 1.), nogrips)})
    return c


def replay_jobs():
    jobs = []
    for d in sorted(OUT.glob('id_*')):
        for label, (correction, scales, fit) in conditions(d).items():
            out = RES / 'replays' / f'{d.name}.{label}.npz'
            cmd = [common.PY, str(common.ANALYSIS / 'twin_replay.py'), str(d), str(out), '--correction', correction,
                   '--scales', *map(str, scales), '--label', label, '--config', str(d / 'twin_r1.yaml')]
            if fit is not None:
                cmd += ['--fit', str(fit)]
            jobs.append((out, cmd))
    return jobs


def execute(job):
    out, cmd = job
    if out.exists():
        return f'skip {out.name}'
    out.parent.mkdir(parents=True, exist_ok=True)
    log = out.with_suffix('.log')
    started = time.time()
    env = dict(os.environ, PYTHONPATH=f"{common.ANALYSIS}:{common.REPO}/src/fabric_twin:{common.REPO}/src/fabric_sim_cell:"
               + os.environ.get('PYTHONPATH', ''))
    with open(log, 'w') as f:
        code = subprocess.call(cmd, cwd=common.ANALYSIS, stdout=f, stderr=subprocess.STDOUT, env=env)
    tail = [x for x in log.read_text().splitlines() if x.strip() and not x.startswith(('Warp', '   ', 'Module'))]
    return f'{"ok" if code == 0 and out.exists() else f"FAILED({code})"} {out.name} {time.time() - started:.0f}s ' \
           f'{tail[-1][:160] if tail else ""}'


def replay(a):
    common.check_drive()
    jobs = [j for j in replay_jobs() if a.filter in j[0].name]
    jobs.sort(key=lambda j: j[0].name)
    print(f'{len(jobs)} jobs, {a.workers} workers', flush=True)
    with ThreadPoolExecutor(a.workers) as pool:
        for line in pool.map(execute, jobs):
            print(time.strftime('%H:%M:%S'), line, flush=True)
    common.write_provenance(RES / 'replays', step='r1 replay', params=dict(t0=12., forecast_every_s=1.),
                            datasets=sorted(OUT.glob('id_*')))


def summarize(path):
    z = np.load(path, allow_pickle=True)
    meta = json.loads(str(z['meta']))
    t = z['t']
    man = meta['manifest']
    lo, hi = man.get('validation_window_s') or man['motion_window_s']
    val = (t >= lo) & (t <= hi)
    w = man.get('warmup') or {'start_s': np.nan, 'end_s': np.nan}
    warm = (t >= w['start_s']) & (t <= w['end_s'])
    ft = z['forecast_t']
    row = dict(dataset=meta['run'], condition=meta['label'], structure=man.get('structure'), material=man.get('material'),
               val_mean_mm=1e3 * float(z['state_mean'][val].mean()), val_p95_mm=1e3 * float(z['state_p95'][val].mean()),
               val_low_dz_mm=1e3 * float(z['state_low_dz'][val].mean()),
               warm_mean_mm=1e3 * float(z['state_mean'][warm].mean()),
               fc1s_mean_mm=1e3 * float(z['forecast_60_mean'].mean()) if len(ft) else np.nan,
               fc033_mean_mm=1e3 * float(z['forecast_20_mean'].mean()) if len(ft) else np.nan,
               seconds=meta['seconds'])
    if 'state_clear_twin' in z.files:     # the twin's clearance from the box against the true one (2026-11-25)
        ct, cr = z['state_clear_twin'][val], z['state_clear_true'][val]
        err = ct - cr
        k = int(np.argmin(cr))
        row.update(val_clear_err_mean_mm=1e3 * float(err.mean()), val_clear_err_abs_p95_mm=1e3 * float(np.percentile(np.abs(err), 95)),
                   val_clear_true_min_mm=1e3 * float(cr.min()), val_clear_twin_at_true_min_mm=1e3 * float(ct[k]),
                   val_clear_overestimate_at_min_mm=1e3 * float(ct[k] - cr[k]))
    fi = meta.get('fit_info') or {}
    row.update(stretch_scale=fi.get('stretch_scale'), bend_scale=fi.get('bend_scale'))
    return row


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)


def table(a):
    from scipy.stats import wilcoxon
    rows = [summarize(p) for p in sorted((RES / 'replays').glob('*.npz'))]
    write_csv(RES / 'replays.csv', rows)
    by = {}
    for r in rows:
        by.setdefault(r['condition'], {})[r['dataset']] = r
    old = {}
    old_csv = common.REPO / 'experiments/sim_eval/results/s3_replays.csv'
    if old_csv.exists():
        for r in csv.DictReader(open(old_csv)):
            old.setdefault(r.get('label') or r.get('condition'), []).append(r)
    dec = []
    for cond, d in sorted(by.items()):
        x = np.array([v['val_mean_mm'] for v in d.values()])
        row = dict(condition=cond, n=len(x), val_mean_mm_median=float(np.median(x)), val_mean_mm_min=float(x.min()),
                   val_mean_mm_max=float(x.max()),
                   fc1s_mm_median=float(np.nanmedian([v['fc1s_mean_mm'] for v in d.values()])),
                   low_dz_mm_median=float(np.median([v['val_low_dz_mm'] for v in d.values()])))
        if cond in old:
            k = next((c for c in ('val_mean_mm', 'validation_mean_mm', 'val_mean') if c in old[cond][0]), None)
            if k:
                row['s3_2026-11-16_val_mean_mm_median'] = float(np.median([float(r[k]) for r in old[cond]]))
        dec.append(row)
    write_csv(RES / 'decomposition.csv', dec)
    pairs = {}
    for a_, b_, what in (('est_nominal', 'off_nominal', 'correction alone'),
                         ('off_fitcoef', 'off_nominal', 'calibration alone (stretch and bending; grips held)'),
                         ('est_fitcoef', 'off_fitcoef', 'correction after calibration'),
                         ('est_fitcoef', 'off_nominal', 'full loop vs grip-driven nominal'),
                         ('off_true', 'off_nominal', 'perfect coefficients'), ('oracle_nominal', 'est_nominal', 'perfect observer'),
                         ('oracle_fitcoef', 'est_fitcoef', 'perfect observer after calibration'),
                         ('off_fitcoef', 'off_true', 'fitted vs true coefficients')):
        common_ds = sorted(set(by.get(a_, {})) & set(by.get(b_, {})))
        if len(common_ds) < 3:
            continue
        dd = np.array([by[a_][k]['val_mean_mm'] - by[b_][k]['val_mean_mm'] for k in common_ds])
        rel = np.array([by[a_][k]['val_mean_mm'] / by[b_][k]['val_mean_mm'] - 1 for k in common_ds])
        pairs[f'{a_} - {b_}'] = dict(what=what, n=len(dd), median_mm=float(np.median(dd)),
                                     median_relative=float(np.median(rel)), better=int((dd < 0).sum()),
                                     p=float(wilcoxon(dd).pvalue) if np.any(dd != 0) else 1.)
    fits = {}
    for d in sorted(OUT.glob('id_*')):
        for tag in FITS:
            f = d / tag / 'result.json'
            if not f.exists():
                continue
            r = json.loads(f.read_text())
            m = json.loads((d / 'manifest.json').read_text())
            b = r.get('bend') or {}
            g = r['grips']['values']
            fits[f'{d.name}/{tag}'] = dict(true_bend=m['true_scales']['bend'], stretch_scale=r['stretch_scale'],
                                           bend_scale=b.get('bend_scale'), bend_identified=b.get('identified'),
                                           bend_verdict=b.get('verdict'), still_cost_mm=r['stretch'].get('cost_mm'),
                                           grip_start_cost_mm=r['grips'].get('start_cost_mm'),
                                           grip_offset_max_cm=100 * max(abs(v) for v in g.values()))
    summary = dict(pairs=pairs, fits=fits)
    (RES / 'summary.json').write_text(json.dumps(summary, indent=1))
    for r in dec:
        print(f"{r['condition']:20s} n={r['n']:2d} val mean {r['val_mean_mm_median']:6.1f} mm "
              f"({r['val_mean_mm_min']:.1f}-{r['val_mean_mm_max']:.1f}) fc1s {r['fc1s_mm_median']:6.1f} "
              f"old {r.get('s3_2026-11-16_val_mean_mm_median', float('nan')):6.1f}")
    for k, v in pairs.items():
        print(f'{k:36s} {v}')
    common.write_provenance(RES, step='r1 table', inputs=[RES / 'replays.csv'])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['prepare', 'fit', 'replay', 'table'])
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--filter', default='')
    a = ap.parse_args()
    dict(prepare=prepare, fit=fit, replay=replay, table=table)[a.step](a)


if __name__ == '__main__':
    main()
