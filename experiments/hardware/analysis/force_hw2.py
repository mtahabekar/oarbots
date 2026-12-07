#!/usr/bin/env python3
"""Pilot for the force claim on the November data (docs/fabric_hardware2_prep.md, section 3). CPU, read only.

    python3 experiments/hardware/analysis/force_hw2.py        (fabric_run.sh paper force_hw2)

The claim under test is NOT a smaller shape error. It is that the twin's mechanics are physically meaningful (its
predicted pull on a grip follows the pull the wrist sensor measures) and that the material can be identified from
force, so the twin adapts to a different fabric. The November runs already hold both sides:
  - twin:     per CBF update the twin's model pull on each grip patch (twin.cbf.jsonl `tension`, capsule_cbf
              ClothMechanics.resultant: the stretch + bending force on the patch, newtons in the twin's model).
              Corners 0 Blue, 1 Silver.
  - measured: the calibrated wrist force (bag force_torque_calibrated). Gate H5 is open (the calibration predates
              the camera stack, ~0.95 kg more tool), so only the CHANGE from the 2 s before the bridge armed is used
              (as in A6): the static tool bias cancels, orientation-dependent gravity error does not.
Per robot and run, over the commanded window: Spearman and Pearson correlation between twin pull and measured change,
the least-squares scale measured = k x twin (through the origin) and its R^2, and the median of each.
A scale k far from 1 with a good correlation says the twin's force has the right shape but the wrong material
(what the force-based identification fixes); a poor correlation says the twin's force is not physically meaningful
at this solver convergence (what the converged-solver check in section 3 tests).
"""
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402

SMOOTH_SEC = 1.0   # moving mean before the change: the arm's joint-velocity motion shakes the 100 Hz sensor (5 N p50)

OUT = catalog.RESULTS / 'hw2'
ROBOTS = ('blue', 'silver')


def rank(x):
    r = np.empty(len(x)); r[np.argsort(x)] = np.arange(len(x)); return r


def twin_tension(run):
    src = hwdata.data_file(run, 'twin.cbf.jsonl.gz', required=False) or hwdata.data_file(run, 'twin.cbf.jsonl')
    import gzip
    opener = gzip.open if src.suffix == '.gz' else open
    t, f = [], []
    with opener(src, 'rt') as fh:
        for line in fh:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            ten = d.get('tension')
            if d.get('twin_time') is None or not isinstance(ten, list) or len(ten) != 4:
                continue
            t.append(float(d['twin_time'])); f.append(ten[:2])
    return np.array(t), np.array(f, float).reshape(-1, 2)


def force_change(run, smooth_sec):
    """Per robot (t, |f - median over the 2 s before arming|), f optionally a `smooth_sec` moving mean; rest std/axis."""
    b = hwdata.bag(run)
    out = {}
    for robot in ROBOTS:
        arm_t, arm = b[f'arm_{robot}_t'], b[f'arm_{robot}']
        t, f = b[f'ft_{robot}_t'], b[f'ft_{robot}'][:, :3]
        on = arm_t[arm > .5]
        if not len(on) or len(t) < 100:
            out[robot] = None; continue
        pre = (t >= on[0] - 2) & (t < on[0])
        if pre.sum() < 10:
            out[robot] = None; continue
        if smooth_sec:
            n = max(1, int(round(smooth_sec / np.median(np.diff(t)))))
            f = np.stack([np.convolve(f[:, i], np.ones(n) / n, 'same') for i in range(3)], 1)
        out[robot] = (t, np.linalg.norm(f - np.median(f[pre], axis=0), axis=1), b[f'ft_{robot}'][pre, :3].std(0))
    return out


def one(run, smooth_sec=SMOOTH_SEC):
    tt, tf = twin_tension(run)
    meas = force_change(run, smooth_sec)
    iv = hwdata.deadman_intervals(run)
    rows = []
    for k, robot in enumerate(ROBOTS):
        row = dict(run=run.id, name=run.name, label=run.label, robot=robot)
        m = meas.get(robot)
        if m is None or not len(tt):
            rows.append(row); continue
        t, f, rest_sd = m
        row['rest_sd_n'] = float(np.linalg.norm(rest_sd))
        win = hwdata.in_intervals(tt, iv) & (tt >= t[0]) & (tt <= t[-1])
        x = tf[win, k]
        y = np.interp(tt[win], t, f)
        ok = np.isfinite(x) & np.isfinite(y)
        x, y = x[ok], y[ok]
        if len(x) < 20:
            rows.append(row); continue
        k_ls = float(x @ y / max(x @ x, 1e-12))
        r2 = float(1 - np.sum((y - k_ls * x) ** 2) / max(np.sum((y - y.mean()) ** 2), 1e-12))
        row.update(n=int(len(x)), twin_p50_n=float(np.median(x)), twin_p95_n=float(np.percentile(x, 95)),
                   meas_p50_n=float(np.median(y)), meas_p95_n=float(np.percentile(y, 95)),
                   spearman=float(np.corrcoef(rank(x), rank(y))[0, 1]), pearson=float(np.corrcoef(x, y)[0, 1]),
                   scale_meas_over_twin=k_ls, r2_scaled=r2)
        rows.append(row)
    return rows


def new_run(folder):
    """A run recorded after 2026-12-06 (not in the catalogue): twin `grip_pull_n` vs the calibrated wrist force, absolute
    (gate H5 passed) and as the change since arming, over the commanded window and over its quasi-static moments
    (both robot commands below 1 cm/s for >= 1 s, 1 s mean force)."""
    from types import SimpleNamespace
    folder = Path(folder).resolve()
    run = SimpleNamespace(day=folder.parent.name.split('_')[0], name=folder.name, folder=folder, id=folder.name,
                          data=catalog.HW_DATA / f'{folder.parent.name}_{folder.name}')
    src = hwdata.data_file(run, 'twin.cbf.jsonl.gz', required=False) or hwdata.data_file(run, 'twin.cbf.jsonl')
    import gzip
    t, pull, speed = [], [], []
    with (gzip.open if src.suffix == '.gz' else open)(src, 'rt') as fh:
        for line in fh:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if d.get('twin_time') is None or d.get('grip_pull_n') is None:
                continue
            t.append(float(d['twin_time'])); pull.append(np.asarray(d['grip_pull_n'], float)[:2])
            speed.append(np.linalg.norm(np.asarray(d.get('follower_command', np.zeros((2, 3))), float), axis=1).max())
    if len(t) < 20:
        return [dict(run=run.id, error='no grip_pull_n in the CBF stream (run predates 2026-12-06?)')]
    t, pull, speed = np.array(t), np.array(pull), np.array(speed)
    still = speed < .01
    dt = np.median(np.diff(t))
    run_len = np.convolve(still.astype(float), np.ones(max(1, int(1/dt))), 'same') >= max(1, int(1/dt))-.5
    quasi = still & run_len
    b = hwdata.bag(run)
    iv = hwdata.deadman_intervals(run)
    rows = []
    for k, robot in enumerate(ROBOTS):
        ft_t, f = b[f'ft_{robot}_t'], b[f'ft_{robot}'][:, :3]
        if len(ft_t) < 100:
            rows.append(dict(run=run.id, robot=robot, error='no wrist force')); continue
        n = max(1, int(round(SMOOTH_SEC/np.median(np.diff(ft_t)))))
        f = np.stack([np.convolve(f[:, i], np.ones(n)/n, 'same') for i in range(3)], 1)
        meas_abs = np.linalg.norm(f, axis=1)
        arm_t, arm = b[f'arm_{robot}_t'], b[f'arm_{robot}']
        on = arm_t[arm > .5]
        pre = (ft_t >= on[0]-2) & (ft_t < on[0]) if len(on) else np.zeros(len(ft_t), bool)
        meas_chg = np.linalg.norm(f-np.median(f[pre], axis=0), axis=1) if pre.sum() > 10 else np.full(len(ft_t), np.nan)
        tw_pre = (t >= on[0]-2) & (t < on[0]) if len(on) else np.zeros(len(t), bool)
        twin_abs = np.linalg.norm(pull[:, k], axis=1)
        twin_chg = (np.linalg.norm(pull[:, k]-np.median(pull[tw_pre, k], axis=0), axis=1) if tw_pre.sum() > 3
                    else np.full(len(t), np.nan))
        win = hwdata.in_intervals(t, iv)
        row = dict(run=run.id, robot=robot)
        for label, sel in (('window', win), ('quasi_static', win & quasi)):
            for kind, x, ym in (('abs', twin_abs, meas_abs), ('change', twin_chg, meas_chg)):
                y = np.interp(t[sel], ft_t, ym); xx = x[sel]
                ok = np.isfinite(x[sel]) & np.isfinite(y)
                if ok.sum() < 10:
                    continue
                xx, y = xx[ok], y[ok]
                row[f'{label}_{kind}_n'] = int(ok.sum())
                row[f'{label}_{kind}_spearman'] = float(np.corrcoef(rank(xx), rank(y))[0, 1])
                row[f'{label}_{kind}_median_abs_error_n'] = float(np.median(np.abs(xx-y)))
                row[f'{label}_{kind}_scale_meas_over_twin'] = float(xx @ y/max(xx @ xx, 1e-12))
                row[f'{label}_{kind}_meas_p50_n'] = float(np.median(y)); row[f'{label}_{kind}_twin_p50_n'] = float(np.median(xx))
        rows.append(row)
    return rows


def main():
    if len(sys.argv) > 2 and sys.argv[1] == '--runs':
        rows = []
        for folder in sys.argv[2:]:
            try:
                rows += new_run(folder)
            except Exception as e:  # noqa: BLE001
                rows.append(dict(run=folder, error=str(e)))
        OUT.mkdir(parents=True, exist_ok=True)
        keys = sorted({k for r in rows for k in r})
        with open(OUT / 'force_new_runs.csv', 'a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
        for r in rows:
            print(json.dumps(r))
        return
    OUT.mkdir(parents=True, exist_ok=True)
    out = {}
    for label, smooth in (('smoothed_1s', SMOOTH_SEC), ('unfiltered', 0.)):
        rows = []
        for run in catalog.closed_loop():
            try:
                rows += one(run, smooth)
            except Exception as e:  # noqa: BLE001  (a run without bag or log is reported, not fatal)
                print(f'{run.id}: {e}')
        out[label] = summarise(rows, label)
    out['note'] = ('measured = |calibrated wrist force - its median over the 2 s before arming| (gate H5 open: change only), '
                   'twin = CBF debug tension on the robot patch; commanded window only')
    (OUT / 'force.json').write_text(json.dumps(out, indent=1))
    print(json.dumps(out, indent=1))


def summarise(rows, label):
    keys = sorted({k for r in rows for k in r}, key=lambda k: list(rows[0]).index(k) if k in rows[0] else 99)
    with open(OUT / f'force_runs_{label}.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    summary = {}
    for robot in ROBOTS + ('both',):
        sel = [r for r in rows if 'n' in r and (robot == 'both' or r['robot'] == robot)]
        if not sel:
            continue
        g = lambda k: np.array([r[k] for r in sel], float)  # noqa: E731
        summary[robot] = dict(runs=len(sel), spearman_median=float(np.nanmedian(g('spearman'))),
                              spearman_iqr=np.nanpercentile(g('spearman'), [25, 75]).round(3).tolist(),
                              pearson_median=float(np.nanmedian(g('pearson'))),
                              scale_median=float(np.nanmedian(g('scale_meas_over_twin'))),
                              scale_iqr=np.nanpercentile(g('scale_meas_over_twin'), [25, 75]).round(3).tolist(),
                              r2_median=float(np.nanmedian(g('r2_scaled'))),
                              twin_p50_median_n=float(np.nanmedian(g('twin_p50_n'))),
                              meas_p50_median_n=float(np.nanmedian(g('meas_p50_n'))),
                              runs_spearman_above_05=int((g('spearman') > .5).sum()),
                              rest_sd_median_n=float(np.nanmedian(g('rest_sd_n'))))
    return summary


if __name__ == '__main__':
    main()
