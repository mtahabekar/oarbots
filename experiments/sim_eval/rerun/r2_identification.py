#!/usr/bin/env python3
"""R2. Identification with known truth on the clean bench (docs/fabric-analysis-procedure.md §9.2; common.py, clean
bench): does the updated warm-up with the stretch and bending identification recover a hidden material?
`fabric_run.sh rerun r2 <step>`:

  script   the hand script: the person's cue moves of the updated warm-up (twin.yaml `warmup`: 194 s, 24 holds; the plan
           computed with fabric_twin.warmup.WarmupScript exactly as the twin does, the simulated person reacting
           `person_reaction_sec` after each cue, peak hand speed below the robots' 0.15 m/s), then a held-out validation
           motion (S1's: lower both 15 cm, tilt, shift, swap the low hand, shift back, raise; peak 0.05 m/s).
           rerun_2026-11/r2/r2_script.{npz,json}
  record   Isaac datasets rerun_2026-11/r2/r2_<structure>_<material>_r<n>/: the carbon plant with a hidden material
           (A: nominal; S: stretch x0.5, bending x3), on the matched mesh (the twin's class: the true answer in the twin's
           coordinates) and the fine mesh; exact hand input (the plant's hands), three cameras, no arm limitations;
           the twin at the carbon nominal with the 3 cm patch grips, CBF unfiltered (robot motion does not depend on the
           model), guard on, warm-up at 15 s. --repeats N
  fit      the identification of stretch and bending (static-fit at fit-apply's numerics: stretch on the still hold,
           then bending on the person's cue moves; patch grips; all cameras) with the grips held at their exact
           measurements (--no-grips), each hypothesis from a settled sag shape (as fit-apply) or from the live twin's
           state (--start-from twin). <dataset>/fit_nogrips/ and fit_twinstart/. User, 25 Nov: in simulation the
           grips are exact, so the calibration test never fits the grip points; the grip-fitted fits of the morning
           (fit_apply/, fit_apply_twinstart/) stay on the drive as a record, their replays in
           results_rerun/r2/replays_gripfit/, and neither is reported.
  replay   the held-out validation motion replayed offline (twin_replay.py, from plant truth, exact grips): nominal,
           identified (each fit), true coefficients; correction off and on. results_rerun/r2/replays/
  table    recovery (fitted vs true stretch and bending), and whether the identification reduces the twin's error
           against the true sheet and its error in the distance to the box (held-out motion, replays):
           results_rerun/r2/{fits.csv, replays.csv, summary.json}
"""
import argparse
import csv
import json
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402

sys.path.insert(0, str(common.REPO / 'scripts/hw'))      # identify_replay (true grip offsets)

OUT = common.RERUN / 'r2'
RES = common.RESULTS / 'r2'
RATE = 60.
WARMUP_AT = 60.0          # runtime.warmup_at_sec (twin time). 60 s: the live twin has converged (<1 mm; at 15 s it was
#                           still 5-14 mm off, which biased the twin-start fits); the twin runs delay_sec behind the clock
START = np.array(common.PLANT_START)
GATHER = 0.02             # each hand 2 cm toward the other at 10.5 s (as S1)
PERSON_PEAK = 0.14        # peak hand speed of a cue move, below the robots' 0.15 m/s
VALIDATION = [            # (hands, displacement m, speed m/s); hands 0 = right (plant corner 2), 1 = left
    ('hold', 2.), ((0, 1), (0, 0, -.15), .05), ('hold', 2.), ((0,), (0, 0, -.12), .05), ('hold', 2.),
    ((0, 1), (.10, 0, 0), .05), ('hold', 2.), ((0,), (0, 0, .12), .05), ((1,), (0, 0, -.12), .05), ('hold', 2.),
    ((0, 1), (-.10, 0, 0), .05), ('hold', 2.), ((1,), (0, 0, .12), .05), ((0, 1), (0, 0, .15), .05), ('hold', 3.)]
DATASETS = [(s, m) for s in ('matched', 'fine') for m in ('A', 'S')]
# stretch and bending only, grips held at their exact measurements (user, 25 Nov: no grip fit in simulation); each
# hypothesis from a settled sag shape (as fit-apply) or from the live twin's state (--start-from twin)
FITS = {'fit_nogrips': ['--no-grips'], 'fit_twinstart': ['--no-grips', '--start-from', 'twin']}


def cosine(t, t0, duration):
    return .5 * (1 - np.cos(np.pi * np.clip((t - t0) / max(duration, 1e-6), 0., 1.)))


def build_script():
    from fabric_twin.warmup import WarmupScript
    cfg = yaml.safe_load(common.HW_TWIN.read_text())['warmup']
    ws = WarmupScript(**cfg)
    times, _, _, _, hands = ws._profile(START)
    w0 = WARMUP_AT + common.CLEAN_LIMITS['delay_sec'] + 1 / RATE   # first twin frame at warmup_at_sec, physical time
    w_end = w0 + float(times[-1])
    t, segments = w_end + 2., []
    t_val0 = t
    for item in VALIDATION:
        if item[0] == 'hold':
            t += item[1]
            continue
        which, d, v = item
        duration = np.linalg.norm(d) / v * np.pi / 2
        segments.append((which, np.array(d, float), t, duration))
        t += duration
    total = t + 2.
    tt = np.arange(1, int(round(total * RATE)) + 1) / RATE
    corners = np.repeat(START[None], len(tt), axis=0).astype(float)
    g = cosine(tt, 10.5, 2.) * GATHER
    corners[:, 2, 0] += g
    corners[:, 3, 0] -= g
    reaction = float(cfg['person_reaction_sec'])
    for k in range(len(times) - 1):
        delta = hands[k + 1] - hands[k]
        reach = np.linalg.norm(delta, axis=1).max()
        if reach == 0:
            continue
        # cosine move after the reaction; at least long enough to stay below PERSON_PEAK
        duration = max(np.pi / 2 * reach / PERSON_PEAK, times[k + 1] - times[k] - reaction)
        corners[:, 2:] += cosine(tt, w0 + times[k] + reaction, duration)[:, None, None] * delta[None]
    for which, d, start, duration in segments:
        for h in which:
            corners[:, 2 + h] += cosine(tt, start, duration)[:, None] * d[None]
    plan = ws.plan()
    timeline = dict(warmup_at_sec=WARMUP_AT, warmup_start_s=w0, warmup_end_s=w_end, warmup_holds=len(plan),
                    validation_window_s=[t_val0, total - 2.], duration_s=float(np.ceil(total)),
                    person_cues=[dict(label=p['label'], start_s=w0 + p['start'], end_s=w0 + p['end']) for p in plan
                                 if p['label'].startswith('hands') or p['label'] == 'apart'],
                    warmup=cfg, gather_m=GATHER, person_peak_mps=PERSON_PEAK, validation=[str(v) for v in VALIDATION])
    return (tt * 1e9).round().astype(np.int64), corners, timeline


def script(a):
    common.check_drive()
    OUT.mkdir(parents=True, exist_ok=True)
    times, corners, timeline = build_script()
    speed = np.linalg.norm(np.diff(corners[:, 2:], axis=0), axis=2).max() * RATE
    if speed > common.HAND_SPEED_LIMIT:
        raise SystemExit(f'peak hand speed {speed:.3f} m/s exceeds {common.HAND_SPEED_LIMIT}')
    np.savez(OUT / 'r2_script.npz', times_ns=times, corners=corners)
    (OUT / 'r2_script.json').write_text(json.dumps(dict(timeline, peak_hand_speed_mps=float(speed)), indent=1))
    print(f"warm-up {timeline['warmup_start_s']:.1f}-{timeline['warmup_end_s']:.1f} s ({timeline['warmup_holds']} holds), "
          f"validation {timeline['validation_window_s'][0]:.1f}-{timeline['validation_window_s'][1]:.1f} s, "
          f"run {timeline['duration_s']:.0f} s; peak hand speed {speed:.3f} m/s")
    common.write_provenance(RES / 'script', step='r2 script', params=timeline)


def record(a):
    common.check_drive()
    timeline = json.loads((OUT / 'r2_script.json').read_text())
    twin = OUT / 'twin_r2.yaml'
    common.clean_twin(twin, identification=True, warmup_at=WARMUP_AT,
                      comment='R2 identification datasets: carbon nominal, CBF unfiltered')
    for r in range(1, a.repeats + 1):
        for structure, material in DATASETS:
            if a.filter and a.filter not in f'{structure}_{material}_r{r}':
                continue
            name = f'r2_{structure}_{material}_r{r}'
            m = common.MATERIALS[material]
            common.isaac_run(OUT / name, hand_script=OUT / 'r2_script.npz', duration=timeline['duration_s'], twin_yaml=twin,
                             sheet_args=common.material_args(material) + common.STRUCTURES[structure], record_depth=True,
                             manifest=dict(study='R2-identification', name=name, structure=structure, material=material,
                                           true_scales=dict(stretch=m['stretch'], bend=m['bend'], shear=1.), repeat=r,
                                           warmup=dict(start_s=timeline['warmup_start_s'], end_s=timeline['warmup_end_s']),
                                           validation_window_s=timeline['validation_window_s'], timeline=timeline))
    common.write_provenance(RES / 'record', step='r2 record', datasets=datasets())


def datasets():
    return sorted(p for p in OUT.glob('r2_*_r*') if (p / 'manifest.json').exists())


def fit(a):
    common.check_drive()
    for d in datasets():
        if a.filter and a.filter not in d.name:
            continue
        for tag, extra in FITS.items():
            if (d / tag / 'result.json').exists():
                continue
            # fit-apply's numerics; a wide stretch search (the hidden material may be off by x2 either way)
            cmd = [str(common.REPO / 'scripts/hw/fabric_run.sh'), 'static-fit', str(d), '--config', str(d / 'twin.yaml'),
                   '--override', 'cells_x=28', 'cells_y=28', 'substeps=8', 'iterations=6', '--tag', tag, '--bend',
                   '--patch-grips', '--stretch-range', '-1.0', '1.0', '--workers', str(a.workers), *extra]
            started = time.time()
            with open(d / f'{tag}.log', 'w') as f:
                code = subprocess.call(cmd, stdout=f, stderr=subprocess.STDOUT)
            print(time.strftime('%H:%M:%S'), 'ok' if code == 0 else f'FAILED({code})', d.name, tag,
                  f'{time.time() - started:.0f}s', flush=True)
    common.write_provenance(RES / 'fits', step='r2 fit', datasets=datasets(), params=dict(fits=FITS, stretch_range=[-1, 1]))


def true_offsets(d, window):
    """Exact grip offsets (static_fit names, m): plant corners minus the measured grips over the fit window."""
    import identify_replay as ir
    w = ir.load(d, window, 1, 128, 1.)
    start, end = int(w.frame_ns[0]), int(w.frame_ns[-1])
    measured = np.median(w.grips, axis=0)
    with np.load(d / 'truth.npz') as z:            # only the corner tracks
        truth_ns, truth_corners = z['times_ns'].astype(np.int64), z['corners'].astype(float)
    truth = np.median(truth_corners[(truth_ns >= start) & (truth_ns <= end)], axis=0)
    g0 = measured
    across = .5 * (g0[2] + g0[3]) - .5 * (g0[0] + g0[1]); across[2] = 0.
    inward = -across / np.linalg.norm(across)
    edge = g0[1] - g0[0]; edge[2] = 0.
    side = edge / np.linalg.norm(edge)
    out = {}
    for c, name in enumerate(('blue', 'silver', 'right', 'left')):
        diff = truth[c] - measured[c]
        out[f'down_{name}'] = float(-diff[2])
        out[f'in_{name}'] = float((1. if c >= 2 else -1.) * diff @ inward)
        out[f'side_{name}'] = float(diff @ side)
    return out


def stretch_interval(r, within_mm=1.0):
    """Stretch scales whose still-hold cost is within `within_mm` of the best (the line search's table), and whether the
    range is bounded inside the searched range on each side: a flat cost (twin start) bounds stretch only from below."""
    hist = r['stretch'].get('history') or []
    tab = hist[-1].get('table') if hist and isinstance(hist[-1], dict) else None
    if not tab:
        return dict(stretch_lo=np.nan, stretch_hi=np.nan, stretch_bounded_below=None, stretch_bounded_above=None)
    x = np.array(sorted(float(k) for k in tab))
    y = np.array([tab[k] for k in sorted(tab, key=float)])
    ok = y <= y.min() + within_mm
    lo, hi = x[ok].min(), x[ok].max()
    return dict(stretch_lo=float(10 ** lo), stretch_hi=float(10 ** hi), stretch_bounded_below=bool(lo > x.min()),
                stretch_bounded_above=bool(hi < x.max()), stretch_cost_span_mm=float(y.max() - y.min()))


def bend_used(r):
    b = r.get('bend') or {}
    return float(b['bend_scale']) if b and (b.get('identified') or b.get('start_excluded')) else 1.


def replay_jobs():
    jobs = []
    for d in datasets():
        m = json.loads((d / 'manifest.json').read_text())['true_scales']
        true = ['--scales', str(m['bend']), '1', '--stretch-scale', str(m['stretch'])]
        conds = {'off_nominal': ('off', None, []), 'est_nominal': ('estimator', None, []),
                 'off_true': ('off', None, true), 'est_true': ('estimator', None, true)}
        for tag in FITS:
            if (d / tag / 'result.json').exists():
                conds[f'off_{tag}'] = ('off', d / tag / 'result.json', [])
                conds[f'est_{tag}'] = ('estimator', d / tag / 'result.json', [])
        for label, (correction, fitfile, extra) in conds.items():
            out = RES / 'replays' / f'{d.name}.{label}.npz'
            cmd = [common.PY, str(common.ANALYSIS / 'twin_replay.py'), str(d), str(out), '--correction', correction,
                   '--label', label, '--t0', '12', *extra] + (['--fit', str(fitfile)] if fitfile else [])
            jobs.append((out, cmd))
    return jobs


def replay(a):
    import r1_decomposition as r1
    jobs = [j for j in replay_jobs() if a.filter in j[0].name]
    print(f'{len(jobs)} jobs, {a.workers} workers', flush=True)
    with ThreadPoolExecutor(a.workers) as pool:
        for line in pool.map(r1.execute, jobs):
            print(time.strftime('%H:%M:%S'), line, flush=True)
    common.write_provenance(RES / 'replays', step='r2 replay', datasets=datasets())


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)


def table(a):
    import r1_decomposition as r1
    rows = []
    for d in datasets():
        man = json.loads((d / 'manifest.json').read_text())
        for tag in FITS:
            f = d / tag / 'result.json'
            if not f.exists():
                continue
            r = json.loads(f.read_text())
            g = r['grips']['values']
            try:
                truth = true_offsets(d, r['window'])
            except Exception as error:   # noqa: BLE001
                print('true offsets failed', d.name, error)
                truth = {}
            b = r.get('bend') or {}
            rows.append(dict(dataset=d.name, structure=man['structure'], material=man['material'], fit=tag,
                             true_stretch=man['true_scales']['stretch'], stretch_scale=r['stretch_scale'],
                             true_bend=man['true_scales']['bend'], bend_scale=b.get('bend_scale'), bend_used=bend_used(r),
                             bend_identified=b.get('identified'), bend_verdict=b.get('verdict'),
                             bend_consistent_log10=b.get('consistent_log10'), still_cost_mm=r['stretch'].get('cost_mm'),
                             **stretch_interval(r),
                             grip_start_cost_mm=r['grips'].get('start_cost_mm'), grip_cost_mm=r['grips'].get('cost_mm'),
                             grip_offset_max_cm=100 * max(abs(v) for v in g.values()),
                             grip_offset_true_max_cm=100 * max(abs(v) for v in truth.values()) if truth else np.nan))
    write_csv(RES / 'fits.csv', rows)
    reps = [r1.summarize(p) for p in sorted((RES / 'replays').glob('*.npz'))]
    if reps:
        write_csv(RES / 'replays.csv', reps)
    summary = {}
    for structure, material in DATASETS:
        for tag in FITS:
            sub = [r for r in rows if r['structure'] == structure and r['material'] == material and r['fit'] == tag]
            if not sub:
                continue
            key = f"{structure}_{material}_{tag.replace('fit_', '')}"
            st = [r['stretch_scale'] for r in sub]
            bu = [r['bend_used'] for r in sub]
            summary[key] = dict(n=len(sub), true_stretch=sub[0]['true_stretch'], true_bend=sub[0]['true_bend'],
                                stretch_scale=[float(np.median(st)), float(min(st)), float(max(st))],
                                stretch_within_1mm=[[r['stretch_lo'], r['stretch_hi']] for r in sub],
                                stretch_bounded=[[r['stretch_bounded_below'], r['stretch_bounded_above']] for r in sub],
                                bend_scale_used=[float(np.median(bu)), float(min(bu)), float(max(bu))],
                                bend_identified=[r['bend_identified'] for r in sub],
                                bend_verdicts=[r['bend_verdict'] for r in sub],
                                grip_offset_max_cm=[r['grip_offset_max_cm'] for r in sub])
            # does the identification reduce the twin's error, and its error in clearance from the box?
            for cond in ('off_nominal', 'off_true', f'off_{tag}', 'est_nominal', 'est_true', f'est_{tag}'):
                sel = [x for x in reps if x['condition'] == cond and x['dataset'].startswith(f'r2_{structure}_{material}_')]
                for metric in ('val_mean_mm', 'val_clear_err_mean_mm', 'val_clear_err_abs_p95_mm'):
                    v = [x[metric] for x in sel if x.get(metric) is not None]
                    if v:
                        summary[key][f'{metric}_{cond}'] = float(np.median(v))
            print(key, json.dumps(summary[key], default=float))
    (RES / 'summary.json').write_text(json.dumps(summary, indent=1, default=float))
    common.write_provenance(RES, step='r2 table', inputs=[RES / 'fits.csv'])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['script', 'record', 'fit', 'replay', 'table'])
    ap.add_argument('--repeats', type=int, default=2)
    ap.add_argument('--workers', type=int, default=6)
    ap.add_argument('--filter', default='')
    a = ap.parse_args()
    dict(script=script, record=record, fit=fit, replay=replay, table=table)[a.step](a)


if __name__ == '__main__':
    main()
