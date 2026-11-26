#!/usr/bin/env python3
"""R3. Reliability and reproducibility of the safety layers on the clean bench (docs/fabric-analysis-procedure.md §9.2,
redefined 2026-11-25 by the user: no setup errors, hand motion within the robots' limit, the default box).
`fabric_run.sh rerun r3 <step>`:

  run    closed-loop carries over the simulated table (the default box; the twin knows it exactly): the hands lower
         0.50 m past it, shift +/-8 cm, rise 0.3 m, every leg at a peak hand speed v <= 0.15 m/s (the robots' cap).
         The plant: fine mesh, carbon with hidden material S (stretch x0.5, bending x3), exact hand input, the plant's own
         arm servo only (no added lag, no walls). The twin: the 3 cm patch grips, stretch and bending as R2's warm-up
         identified them on this plant, margin 9.5 cm, guard on, estimator feedback on.
           system   the identified twin; v 0.05 0.10 0.15, 3 repeats each
           nominal  the wrong twin: the carbon nominal, no identification (the plant is x0.5 stretch, x3 bending); v 0.10
                    0.15, 3 repeats
           true     the twin with the plant's true scales (x0.5, x3); v 0.10 0.15, 3 repeats
           cbf_off  CBF off (guard on), v 0.10 0.15
         Safety is scored on the true sheet; the live twin's clearance error (its distance to the box minus the true
         one) shows how far a wrong twin misjudges it.
  replay offline (GPU, after the Isaac runs): every recorded system carry replayed (twin_replay.py, from truth at 12 s,
         the recorded grips and estimates) with the nominal, identified and true coefficients, correction off and on:
         the same motion for every twin, so the twin's state error and clearance error differ only by its coefficients.
         results_rerun/r3/replays/
  score  score.py on every run; results_rerun/r3/runs.csv, summary.csv (per condition and speed: median, range),
         replays.csv
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402

OUT = common.RERUN / 'r3'
RES = common.RESULTS / 'r3'
DESCENT = 0.50
MATERIAL = 'S'
RUNS = ([dict(cond=c, v=v, repeat=r) for r in (1, 2, 3) for v in (.10, .15) for c in ('system', 'nominal', 'true')]
        + [dict(cond='system', v=.05, repeat=r) for r in (1, 2, 3)]
        + [dict(cond='cbf_off', v=v, repeat=1) for v in (.10, .15)])


def name(c):
    return f"r3_{c['cond']}_v{c['v']:.2f}_r{c['repeat']}"


def run(a):
    ident = common.identified_material('fine', MATERIAL)
    if ident is None:
        raise SystemExit('R2 has not identified the fine plant yet (results_rerun/r2/summary.json)')
    for c in RUNS:
        if a.filter and a.filter not in name(c):
            continue
        n = name(c)
        script = OUT / 'scripts' / f"carry_v{c['v']:.2f}_d{DESCENT:.2f}.npz"
        script.parent.mkdir(parents=True, exist_ok=True)
        duration, window = common.carry_script(script, c['v'], descent=DESCENT)
        true = common.MATERIALS[MATERIAL]
        stretch, bend = {'nominal': (1., 1.), 'true': (true['stretch'], true['bend'])}.get(c['cond'], ident)
        twin = OUT / 'configs' / f'{n}.yaml'
        common.clean_twin(twin, stretch_scale=stretch, bend_scale=bend, cbf=c['cond'] != 'cbf_off', comment=f'R3 {n}')
        common.isaac_run(OUT / n, hand_script=script, duration=duration, twin_yaml=twin,
                         sheet_args=common.material_args(MATERIAL) + common.STRUCTURES['fine'],
                         manifest=dict(study='R3-reliability', name=n, condition=c['cond'], repeat=c['repeat'],
                                       leader_speed=c['v'], descent_m=DESCENT, material=MATERIAL, margin_m=.095,
                                       twin_scales=dict(stretch=stretch, bend=bend), motion_window_s=window))
    common.write_provenance(RES / 'runs', step='r3 run', params=dict(runs=RUNS, descent=DESCENT, material=MATERIAL,
                            identified=ident), datasets=sorted(OUT.glob('r3_*')))


KEYS = ('true_min_m', 'true_p5_m', 'contact_time_s', 'below_margin_s', 'below_margin_depth_ms', 'hand_speed_p95_mps',
        'robot_speed_p95_mps', 'pull_robot_p95_n', 'pull_robot_max_n', 'twin_capsule_min_m', 'relaxed_share',
        'guard_active_share', 'guard_min_slack_m', 'twin_error_p95_m', 'formation_error_p95_m', 'twin_clear_err_median_m',
        'twin_clear_err_abs_p95_m', 'twin_overestimate_at_true_min_m', 'twin_clear_min_m')


def replay(a):
    import r1_decomposition as r1
    from concurrent.futures import ThreadPoolExecutor
    import time
    ident = common.identified_material('fine', MATERIAL)
    true = common.MATERIALS[MATERIAL]
    base = OUT / 'configs' / 'replay_nominal.yaml'
    common.clean_twin(base, comment='R3 replays: the nominal twin; coefficients set per condition')
    coeffs = {'nominal': (1., 1.), 'identified': ident, 'true': (true['stretch'], true['bend'])}
    jobs = []
    for d in sorted(OUT.glob('r3_system_*')):
        if not (d / 'manifest.json').exists():
            continue
        for label, (k, b) in coeffs.items():
            for correction in ('off', 'estimator'):
                out = RES / 'replays' / f"{d.name}.{'est' if correction == 'estimator' else 'off'}_{label}.npz"
                jobs.append((out, [common.PY, str(common.ANALYSIS / 'twin_replay.py'), str(d), str(out), '--correction',
                                   correction, '--label', f"{'est' if correction == 'estimator' else 'off'}_{label}",
                                   '--config', str(base), '--scales', str(b), '1', '--stretch-scale', str(k)]))
    print(f'{len(jobs)} jobs', flush=True)
    with ThreadPoolExecutor(a.workers) as pool:
        for line in pool.map(r1.execute, jobs):
            print(time.strftime('%H:%M:%S'), line, flush=True)
    rows = [r1.summarize(p) for p in sorted((RES / 'replays').glob('*.npz'))]
    write_csv(RES / 'replays.csv', rows)
    for cond in sorted({r['condition'] for r in rows}):
        sel = [r for r in rows if r['condition'] == cond]
        print(f"{cond:16s} n={len(sel)} state error {np.median([r['val_mean_mm'] for r in sel]):6.1f} mm, clearance error "
              f"{np.median([r.get('val_clear_err_mean_mm', np.nan) for r in sel]):+6.1f} mm, at the true closest approach "
              f"{np.median([r.get('val_clear_overestimate_at_min_mm', np.nan) for r in sel]):+6.1f} mm")
    common.write_provenance(RES / 'replays', step='r3 replay', params=dict(coefficients=coeffs),
                            datasets=sorted(OUT.glob('r3_system_*')))


def score(a):
    import score as sc
    rows = []
    for d in sorted(OUT.glob('r3_*')):
        if not (d / 'manifest.json').exists():
            continue
        s = json.loads((d / 'score_rerun.json').read_text()) if (d / 'score_rerun.json').exists() and not a.force \
            else sc.score(d)
        m = json.loads((d / 'manifest.json').read_text())
        rows.append(dict(name=d.name, condition=m['condition'], v=m['leader_speed'], repeat=m['repeat'],
                         **{k: s.get(k) for k in KEYS}, follow_lag_s=float(np.nanmean(s.get('follow_lag_s') or [np.nan]))))
        print(f"{d.name:28s} min {100 * rows[-1]['true_min_m']:6.1f} cm  contact {rows[-1]['contact_time_s']:.2f} s  "
              f"below margin {rows[-1]['below_margin_s']:.2f} s  pull p95 {rows[-1].get('pull_robot_p95_n') or np.nan:.1f} N",
              flush=True)
    write_csv(RES / 'runs.csv', rows)
    summ = []
    for cond in ('system', 'nominal', 'true', 'cbf_off'):
        for v in sorted({r['v'] for r in rows if r['condition'] == cond}):
            sel = [r for r in rows if r['condition'] == cond and r['v'] == v]
            out = dict(condition=cond, v=v, n=len(sel), contacts=sum(r['contact_time_s'] > 0 for r in sel))
            for k in ('true_min_m', 'below_margin_s', 'pull_robot_p95_n', 'twin_error_p95_m', 'twin_clear_err_median_m',
                      'twin_overestimate_at_true_min_m'):
                x = np.array([r[k] for r in sel if r.get(k) is not None], float)
                if len(x):
                    out.update({f'{k}_median': float(np.median(x)), f'{k}_min': float(x.min()), f'{k}_max': float(x.max())})
            summ.append(out)
            print(out)
    write_csv(RES / 'summary.csv', summ)
    common.write_provenance(RES, step='r3 score', inputs=[RES / 'runs.csv', RES / 'summary.csv'],
                            datasets=sorted(OUT.glob('r3_*')))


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
    ap.add_argument('step', choices=['run', 'replay', 'score'])
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--filter', default='')
    ap.add_argument('--force', action='store_true')
    a = ap.parse_args()
    dict(run=run, replay=replay, score=score)[a.step](a)


if __name__ == '__main__':
    main()
