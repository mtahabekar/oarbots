#!/usr/bin/env python3
"""Force-based identification of the sheet's stretch stiffness from a pull staircase (docs/fabric_hardware2_prep.md §3).

    fabric_run.sh paper pull <run folder> [--replay] [--solvers 8x6,32x20]

The staircase (WarmupScript pull_m, `PROFILE=pull fabric_run.sh warmup-twin`) moves both robot grips away from the
person's hands in steps of a few millimetres to 2-4 cm and back down, holding each step. At a hold the sheet is
quasi-static and its shape is imposed by the four grips, so the pull on each grip is set by the material: the hold
is a tensile test of the whole sheet. Shape cannot do this: a taut sheet has nearly the same shape at any stiffness
(the shape fits of 2026-11-21 moved between x0.034 and x1.04 of nominal with the solver settings alone).

Inputs from the run (all logged by the twin node, debug stream twin.cbf.jsonl): `grip_pull_n` (the twin's pull on each
grip, world vectors, at the run's material), `measured_pull_change_n` (|wrist force - its value at the staircase
start|, N, both robots), `warmup_pulling`; and twin.npz (the four measured grips) for the replay.

1. Holds: frames in the staircase with the robot command below 3 mm/s for >= 1.5 s; per hold the median over its
   last 1.5 s of the measured change m and of the twin's change p = |P - P(start)| on the two robot grips.
2. First-order estimate: the pull of a sheet held at imposed corners scales with the stiffness, so
   scale = sum(m p) / sum(p^2) (least squares through the origin) and stretch_force = scale x the run's stretch.
   Reported with R^2, the leave-one-hold-out prediction error, and the loading/unloading difference at equal steps
   (hysteresis: a viscoelastic or slipping grip shows here, and the linear model then does not hold).
3. --replay (GPU): re-simulates the logged grips over the staircase with the twin at stretch x s for s on a log grid,
   for each solver in --solvers (substeps x iterations; the run's own and a converged one), and picks s minimising
   the hold error. A solver-independent result (the converged one) is the physical stiffness; the run's solver's
   result is the effective value the live twin needs at its speed. Their ratio is the solver's softening.
Outputs: <run>/pull_identify/result.json (+ holds.csv).
"""
import argparse
import csv
import dataclasses
import gzip
import json
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
HOLD_SPEED = .003
HOLD_SEC = 1.5


def debug_rows(run):
    path = next((p for p in (run / 'twin.cbf.jsonl.gz', run / 'twin.cbf.jsonl') if p.exists()), None)
    if path is None:
        sys.exit(f'{run}: no twin.cbf.jsonl(.gz)')
    rows = []
    with (gzip.open if path.suffix == '.gz' else open)(path, 'rt') as f:
        for line in f:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if d.get('twin_time') is not None and d.get('grip_pull_n') is not None:
                rows.append(d)
    return rows


def holds(rows):
    """[(start index, end index)] of staircase holds; plus the staircase's first index."""
    pulling = np.array([bool(d.get('warmup_pulling')) for d in rows])
    if not pulling.any():
        sys.exit('no staircase frames (warmup_pulling) in the debug stream: run with PROFILE=pull')
    t = np.array([d['twin_time'] for d in rows])
    speed = np.array([np.linalg.norm(np.asarray(d.get('follower_command', np.zeros((2, 3))), float), axis=1).max()
                      for d in rows])
    still = pulling & (speed < HOLD_SPEED)
    out, k = [], 0
    while k < len(rows):
        if still[k]:
            j = k
            while j+1 < len(rows) and still[j+1]:
                j += 1
            if t[j]-t[k] >= HOLD_SEC:
                out.append((k, j))
            k = j+1
        else:
            k += 1
    return out, int(np.flatnonzero(pulling)[0]), t


def hold_table(rows, segments, first, t):
    p0 = np.asarray(rows[max(first-1, 0)]['grip_pull_n'], float)[:2]
    table = []
    for a, b in segments:
        sel = [k for k in range(a, b+1) if t[k] >= t[b]-HOLD_SEC]
        meas = np.array([[np.nan if v is None else v for v in rows[k].get('measured_pull_change_n') or [None, None]]
                         for k in sel], float)
        twin = np.array([np.linalg.norm(np.asarray(rows[k]['grip_pull_n'], float)[:2]-p0, axis=1) for k in sel])
        table.append(dict(t0=float(t[a]), t1=float(t[b]), meas_blue=float(np.nanmedian(meas[:, 0])),
                          meas_silver=float(np.nanmedian(meas[:, 1])), twin_blue=float(np.median(twin[:, 0])),
                          twin_silver=float(np.median(twin[:, 1]))))
    return table, p0


def first_order(table):
    m = np.array([[h['meas_blue'], h['meas_silver']] for h in table]).ravel()
    p = np.array([[h['twin_blue'], h['twin_silver']] for h in table]).ravel()
    ok = np.isfinite(m) & np.isfinite(p)
    m, p = m[ok], p[ok]
    if len(m) < 4 or p @ p <= 0:
        return dict(error='fewer than two holds with both forces')
    scale = float(m @ p/(p @ p))
    r2 = float(1-np.sum((m-scale*p)**2)/max(np.sum((m-m.mean())**2), 1e-12))
    loo = []
    for k in range(0, len(m), 2):   # leave one hold (both robots) out
        keep = np.ones(len(m), bool); keep[k:k+2] = False
        s = m[keep] @ p[keep]/max(p[keep] @ p[keep], 1e-12)
        loo += list(np.abs(m[k:k+2]-s*p[k:k+2]))
    return dict(scale=scale, r2=r2, loo_abs_error_n_median=float(np.median(loo)), loo_abs_error_n_max=float(np.max(loo)),
                measured_max_n=float(m.max()), twin_max_n=float(p.max()), points=int(len(m)))


def hysteresis(table):
    """Holds come up the staircase and back down: pair the k-th from the start with the k-th from the end."""
    out = []
    for k in range(len(table)//2):
        up, down = table[k], table[-1-k]
        out.append(dict(step=k+1, blue_up=up['meas_blue'], blue_down=down['meas_blue'], silver_up=up['meas_silver'],
                        silver_down=down['meas_silver']))
    return out


def refine(errors):
    """Vertex of a parabola in log(scale) through the best grid point and its neighbours (rms^2); the grid point at an end."""
    k = int(np.argmin([e['rms_n'] for e in errors]))
    if k in (0, len(errors)-1):
        return errors[k]['scale']
    x = np.log([errors[i]['scale'] for i in (k-1, k, k+1)])
    y = np.array([errors[i]['rms_n'] for i in (k-1, k, k+1)])**2
    a, b, _ = np.polyfit(x, y, 2)
    return float(np.exp(np.clip(-b/(2*a), x[0], x[2]))) if a > 0 else errors[k]['scale']


def replay(run, data, rows, segments, first, t, solvers, scales):
    sys.path.insert(0, str(REPO / 'src/fabric_twin'))
    from fabric_twin.cbf import GripPull
    from fabric_twin.cloth import TwinCloth
    from fabric_twin.node import load_twin_config
    spec = load_twin_config(str(run / 'cell/twin.yaml'))[0]
    tw = np.load(data / 'twin.npz')
    ct, corners = tw['corners_ns']/1e9, tw['corners'].astype(float)
    start, end = t[first]-3., t[segments[-1][1]]+.5     # 3 s before the staircase to settle the start state
    sel = (ct >= start) & (ct <= end)
    ct, corners = ct[sel], corners[sel]
    meas = np.array([[np.nanmedian([np.nan if v is None else v for v in [rows[k]['measured_pull_change_n'][r]
                                     for k in range(a, b+1) if t[k] >= t[b]-HOLD_SEC]]) for r in (0, 1)]
                     for a, b in segments])
    hold_at = [(t[a]+t[b])/2 for a, b in segments]
    out = {}
    for solver in solvers:
        sub, it = (int(x) for x in solver.split('x'))
        errors = []
        for s in scales:
            sp = dataclasses.replace(spec, substeps=sub, iterations=it,
                                     stretch=(spec.stretch[0]*s, spec.stretch[1]*s, spec.stretch[2]))
            cloth = TwinCloth(sp, corners[0])
            meter = GripPull(cloth)
            for _ in range(120):
                cloth.step(corners[0])
            p0, pulls, k = None, [], 0
            for i in range(len(ct)):
                cloth.step(corners[i])
                if p0 is None and ct[i] >= t[first]:
                    p0 = meter.world()[:2]
                while k < len(hold_at) and ct[i] >= hold_at[k]:
                    pulls.append(np.linalg.norm(meter.world()[:2]-p0, axis=1)); k += 1
            pulls = np.array(pulls)
            ok = np.isfinite(meas[:len(pulls)])
            rms = float(np.sqrt(np.mean((pulls[ok]-meas[:len(pulls)][ok])**2)))
            errors.append(dict(scale=float(s), stretch=float(spec.stretch[0]*s), rms_n=rms, pulls=pulls.round(3).tolist()))
            print(f'  {solver} stretch x{s:.3g}: hold RMS {rms:.2f} N', flush=True)
        best = min(errors, key=lambda e: e['rms_n'])
        out[solver] = dict(best_scale=best['scale'], best_stretch=best['stretch'], best_rms_n=best['rms_n'],
                           refined_scale=refine(errors), grid=errors)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', type=Path, help='the warm-up run folder under experiments/hardware/sessions')
    ap.add_argument('--data', type=Path, help='folder with twin.npz (default: the run folder, else fabric_hw_data)')
    ap.add_argument('--replay', action='store_true')
    ap.add_argument('--solvers', default='8x6,32x20')
    ap.add_argument('--scales', default='0.03,0.1,0.3,1,3,10,30')
    a = ap.parse_args()
    run = a.run.resolve()
    rows = debug_rows(run)
    segments, first, t = holds(rows)
    table, p0 = hold_table(rows, segments, first, t)
    result = dict(run=str(run), holds=len(table), first_order=first_order(table), hysteresis=hysteresis(table),
                  twin_start_pull_n=np.round(p0, 3).tolist())
    if a.replay:
        data = a.data or (run if (run / 'twin.npz').exists() else
                          Path('/home/taha/fabric_hw_data') / f'{run.parent.name}_{run.name}')
        result['replay'] = replay(run, data, rows, segments, first, t, a.solvers.split(','),
                                  [float(x) for x in a.scales.split(',')])
    out = run / 'pull_identify'
    out.mkdir(exist_ok=True)
    (out / 'result.json').write_text(json.dumps(result, indent=1))
    with open(out / 'holds.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(table[0]) if table else ['t0']); w.writeheader(); w.writerows(table)
    print(json.dumps({k: v for k, v in result.items() if k != 'replay'}, indent=1))
    if 'replay' in result:
        print(json.dumps({k: {kk: vv for kk, vv in v.items() if kk != 'grid'} for k, v in result['replay'].items()}, indent=1))


if __name__ == '__main__':
    main()
