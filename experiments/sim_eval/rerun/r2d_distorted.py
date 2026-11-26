#!/usr/bin/env python3
"""R2d. The warm-up identification from a deliberately wrong twin, with known truth (offline, on R2's 8 datasets).

User, 25 Nov evening: a warm-up on a twin that already fits can only keep its values, which cannot be told from a fit
that learned nothing (rule of 20 Nov: start about one decade off). Only the identifiable direction is tested: a twin
that stretches more (stretch coefficient x0.1 of the truth) and bends less (bending coefficient x10 of the truth); the
other direction cannot be identified (a still hold bounds stretch only from below; a softer bend looks the same).
Stretch and bending only, grips held at their exact measurements (no grip fit in simulation).

`fabric_run.sh rerun r2d <step>`:

  config   per dataset and case, the recorded twin.yaml with the sheet's stretch (weft, warp) and bending set to the
           plant's true values times the case's distortion: <dataset>/twin_r2d_<case>.yaml
             s   stretch x0.1, bending true        (hardware D1's direction)
             b   stretch true, bending x10         (hardware D5's direction)
             sb  stretch x0.1, bending x10         (combined)
  fit      static-fit at fit-apply's numerics from the distorted config, --no-grips, stretch searched -1..+2 decades and
           bending -2..+2 around the start (reach beyond the one-decade distortion); each hypothesis from a settled
           sag shape (as fit-apply; faithful offline) and from the live twin's state (approximate here: the recorded
           live twin ran the nominal coefficients, not the distorted ones). <dataset>/fitd_<case>_<start>/
  replay   the held-out validation motion (twin_replay.py, from plant truth at 12 s, recorded grips, correction off):
           the distorted twin and each fitted twin; R2's nominal and true replays are reused. results_rerun/r2d/replays/
  table    visibility (the distorted twin worse than the true one in every repeat, held-out and on the fit's own
           windows), recovery (fitted vs true stretch and bending, share of the log distance removed), and whether the
           fit reduces the twin's error against the true sheet and its clearance error: results_rerun/r2d/
"""
import argparse
import json
import math
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402
import r1_decomposition as r1  # noqa: E402
import r2_identification as r2  # noqa: E402

RES = common.RESULTS / 'r2d'
CASES = {'s': (0.1, 1.), 'b': (1., 10.), 'sb': (0.1, 10.)}     # (stretch, bending) multipliers on the plant's truth
STARTS = {'sag': [], 'twin': ['--start-from', 'twin']}
STRETCH_RANGE = (-1.0, 2.0)
BEND_RANGE = (-2.0, 2.0)


def truth(d):
    return json.loads((d / 'manifest.json').read_text())['true_scales']


def config_path(d, case):
    return d / f'twin_r2d_{case}.yaml'


def config(a):
    common.check_drive()
    for d in r2.datasets():
        t = truth(d)
        base = yaml.safe_load((d / 'twin.yaml').read_text())
        for case, (ms, mb) in CASES.items():
            c = yaml.safe_load((d / 'twin.yaml').read_text())
            ks, kb = t['stretch'] * ms, t['bend'] * mb        # relative to the recorded (nominal) twin
            st = base['sheet']['stretch']
            c['sheet']['stretch'] = [st[0] * ks, st[1] * ks, st[2]]
            c['sheet']['bend'] = [v * kb for v in base['sheet']['bend']]
            config_path(d, case).write_text(
                f'# R2d distorted twin ({time.strftime("%Y-%m-%d %H:%M")}): case {case}, stretch x{ms:g} and bending '
                f'x{mb:g} of the plant truth (stretch x{t["stretch"]:g}, bending x{t["bend"]:g} of nominal)\n'
                + yaml.safe_dump(c, sort_keys=False))
            print('wrote', config_path(d, case))
    common.write_provenance(RES, step='r2d config', params=dict(cases=CASES), datasets=r2.datasets())


def fit(a):
    common.check_drive()
    for d in r2.datasets():
        if a.filter and a.filter not in d.name:
            continue
        for case in CASES:
            for start, extra in STARTS.items():
                tag = f'fitd_{case}_{start}'
                if (d / tag / 'result.json').exists():
                    continue
                cmd = [str(common.REPO / 'scripts/hw/fabric_run.sh'), 'static-fit', str(d), '--config',
                       str(config_path(d, case)), '--override', 'cells_x=28', 'cells_y=28', 'substeps=8', 'iterations=6',
                       '--tag', tag, '--bend', '--patch-grips', '--no-grips', '--stretch-range', *map(str, STRETCH_RANGE),
                       '--bend-range', *map(str, BEND_RANGE), '--workers', str(a.workers), *extra]
                started = time.time()
                with open(d / f'{tag}.log', 'w') as f:
                    code = subprocess.call(cmd, stdout=f, stderr=subprocess.STDOUT)
                print(time.strftime('%H:%M:%S'), 'ok' if code == 0 else f'FAILED({code})', d.name, tag,
                      f'{time.time() - started:.0f}s', flush=True)
    common.write_provenance(RES / 'fits', step='r2d fit', datasets=r2.datasets(),
                            params=dict(cases=CASES, starts=STARTS, stretch_range=STRETCH_RANGE, bend_range=BEND_RANGE))


def replay_jobs():
    jobs = []
    for d in r2.datasets():
        conds = {}
        for case in CASES:
            conds[f'off_dist_{case}'] = (config_path(d, case), None)
            for start in STARTS:
                f = d / f'fitd_{case}_{start}' / 'result.json'
                if f.exists():
                    conds[f'off_fitd_{case}_{start}'] = (config_path(d, case), f)
        for label, (cfg, fitfile) in conds.items():
            out = RES / 'replays' / f'{d.name}.{label}.npz'
            cmd = [common.PY, str(common.ANALYSIS / 'twin_replay.py'), str(d), str(out), '--correction', 'off',
                   '--label', label, '--t0', '12', '--config', str(cfg)] + (['--fit', str(fitfile)] if fitfile else [])
            jobs.append((out, cmd))
    return jobs


def replay(a):
    jobs = [j for j in replay_jobs() if a.filter in j[0].name]
    print(f'{len(jobs)} jobs, {a.workers} workers', flush=True)
    with ThreadPoolExecutor(a.workers) as pool:
        for line in pool.map(r1.execute, jobs):
            print(time.strftime('%H:%M:%S'), line, flush=True)
    common.write_provenance(RES / 'replays', step='r2d replay', datasets=r2.datasets())


def log_removed(start, fitted, true):
    """Share of the log10 distance from the truth that the fit removed (1 = recovered, 0 = unchanged, < 0 = worse)."""
    d0 = abs(math.log10(start / true))
    return float('nan') if d0 < 1e-9 else 1. - abs(math.log10(fitted / true)) / d0


def table(a):
    rows = []
    for d in r2.datasets():
        man = json.loads((d / 'manifest.json').read_text())
        t = man['true_scales']
        for case, (ms, mb) in CASES.items():
            for start in STARTS:
                f = d / f'fitd_{case}_{start}' / 'result.json'
                if not f.exists():
                    continue
                r = json.loads(f.read_text())
                b = r.get('bend') or {}
                ks, kb = float(r['stretch_scale']), r2.bend_used(r)     # relative to the distorted start
                iv = r2.stretch_interval(r)
                rows.append(dict(
                    dataset=d.name, structure=man['structure'], material=man['material'], case=case, start=start,
                    true_stretch=t['stretch'], true_bend=t['bend'],
                    start_stretch_rel_true=ms, start_bend_rel_true=mb,
                    fitted_stretch_rel_true=ms * ks, fitted_bend_rel_true=mb * kb,
                    bend_found_rel_true=mb * float(b.get('bend_scale', 1.)),
                    stretch_removed=log_removed(ms, ms * ks, 1.), bend_removed=log_removed(mb, mb * kb, 1.),
                    stretch_within_1mm_rel_true=[ms * iv['stretch_lo'], ms * iv['stretch_hi']],
                    stretch_bounded=[iv['stretch_bounded_below'], iv['stretch_bounded_above']],
                    still_start_cost_mm=r['stretch'].get('start_cost_mm'), still_cost_mm=r['stretch'].get('cost_mm'),
                    bend_start_minus_best_mm=b.get('start_minus_best_mm'), bend_verdict=b.get('verdict'),
                    bend_within_1mm_rel_true=[mb * 10 ** v for v in b.get('consistent_log10', [])]))
    r2.write_csv(RES / 'fits.csv', rows)
    reps = [r1.summarize(p) for p in sorted((RES / 'replays').glob('*.npz'))]
    reps += [r1.summarize(p) for p in sorted((common.RESULTS / 'r2' / 'replays').glob('*.npz'))
             if p.name.split('.')[1] in ('off_nominal', 'off_true')]
    r2.write_csv(RES / 'replays.csv', reps)
    by = {(x['dataset'], x['condition']): x for x in reps}
    summary = {}
    for structure, material in r2.DATASETS:
        ds = sorted({r['dataset'] for r in rows if r['structure'] == structure and r['material'] == material})
        for case in CASES:
            for start in STARTS:
                sub = [r for r in rows if r['dataset'] in ds and r['case'] == case and r['start'] == start]
                if not sub:
                    continue
                key = f'{structure}_{material}_{case}_{start}'
                s = dict(n=len(sub),
                         fitted_stretch_rel_true=[r['fitted_stretch_rel_true'] for r in sub],
                         fitted_bend_rel_true=[r['fitted_bend_rel_true'] for r in sub],
                         stretch_removed=[r['stretch_removed'] for r in sub], bend_removed=[r['bend_removed'] for r in sub],
                         stretch_within_1mm_rel_true=[r['stretch_within_1mm_rel_true'] for r in sub],
                         bend_verdicts=[r['bend_verdict'] for r in sub],
                         still_cost_start_to_fit_mm=[[r['still_start_cost_mm'], r['still_cost_mm']] for r in sub],
                         bend_start_minus_best_mm=[r['bend_start_minus_best_mm'] for r in sub])
                for metric in ('val_mean_mm', 'val_clear_err_mean_mm', 'val_clear_err_abs_p95_mm'):
                    for cond, label in (('off_dist_' + case, 'distorted'), (f'off_fitd_{case}_{start}', 'fitted'),
                                        ('off_true', 'true'), ('off_nominal', 'nominal')):
                        v = [by[(x, cond)][metric] for x in ds if (x, cond) in by and by[(x, cond)].get(metric) is not None]
                        if v:
                            s[f'{metric}_{label}'] = [float(y) for y in v]
                dist, fitted, true = (s.get(f'val_mean_mm_{k}') for k in ('distorted', 'fitted', 'true'))
                if dist and true and len(dist) == len(true):
                    s['visible_heldout'] = [bool(x > y) for x, y in zip(dist, true)]     # distorted worse than true
                    if fitted and len(fitted) == len(dist):
                        s['mismatch_removed'] = [float((x - f) / (x - y)) if x - y > 1e-9 else float('nan')
                                                 for x, f, y in zip(dist, fitted, true)]
                summary[key] = s
                print(key, json.dumps(s, default=float))
    (RES / 'summary.json').write_text(json.dumps(summary, indent=1, default=float))
    common.write_provenance(RES, step='r2d table', inputs=[RES / 'fits.csv', RES / 'replays.csv'])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['config', 'fit', 'replay', 'table'])
    ap.add_argument('--workers', type=int, default=6)
    ap.add_argument('--filter', default='')
    a = ap.parse_args()
    dict(config=config, fit=fit, replay=replay, table=table)[a.step](a)


if __name__ == '__main__':
    main()
