#!/usr/bin/env python3
"""Choose the online wrist-force filter (fabric_twin/force_filter.py) from the 8 Dec 2026 carries.

Replays each recorded calibrated world-frame force (results/postfit_six/calibrated_ft/<run>/world_forces.npz),
sample by sample at its own stamps, through the same causal filter class the twin runs. There is no ground
truth for the sheet's load, so each causal setting is scored against a zero-phase (non-causal, offline only)
Butterworth low-pass of the same signal on a 100 Hz grid: the error then contains both leaked vibration and
the causal filter's delay. Two reference cut-offs (1 and 2 Hz) are reported so the choice does not follow from
the reference alone. Development runs 105115/105548 choose; the other four runs are reported as validation.

Also reported: noise spectrum while moving vs still, the legacy 0.5 s trailing per-axis median
(node.py measured_pull_change) and residual ripple while still.

Usage: python3 experiments/hardware/analysis/ft_online_design.py  (writes results/ft_online_design/)
"""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.signal import butter, sosfiltfilt, welch

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / 'src/fabric_twin'))
from ft_filter_review import moving  # noqa: E402
from fabric_twin.force_filter import WristForceFilter  # noqa: E402

RESULTS = REPO / 'experiments/hardware/results'
OUT = RESULTS / 'ft_online_design'
RUNS = ('105115', '105548', '110215', '111109', '111441', '111807')
DEVELOPMENT = {'105115', '105548'}
ROBOTS = ('blue', 'silver')
REFERENCES_HZ = (1., 2.)
BANDS = ((0, .5), (.5, 1), (1, 2), (2, 4), (4, 8), (8, 15), (15, 50))
CANDIDATES = [dict(cutoff_hz=c, order=o, hampel=h) for c in (1., 1.5, 2., 3., 4.) for o in (2, 4) for h in (True, False)]


def load(rid):
    w = np.load(RESULTS / f'postfit_six/calibrated_ft/live_{rid}/world_forces.npz')
    bag = dict(np.load(RESULTS / f'run_checks/live_{rid}/cache/2026-12-08_live_{rid}/bag.npz'))
    return w, bag


def replay(t, f, grid, cand):
    flt = WristForceFilter(cutoff_hz=cand['cutoff_hz'], order=cand['order'],
                           hampel_window=7 if cand['hampel'] else 1, hampel_floor_n=1.)
    out_t, out = [], []
    for ti, fi in zip(t, f):
        value = flt.update(ti, fi)
        out_t.append(flt.grid_t); out.append(value)
    # The filter's output as the controller would see it at each grid time: the newest value produced by then.
    idx = np.searchsorted(np.array(out_t), grid, side='right')-1
    y = np.array(out)[idx.clip(0)]
    y[idx < 0] = np.nan
    return y, flt


def trailing_median(t, f, grid, window=.5):
    y = np.full((len(grid), 3), np.nan)
    lo = np.searchsorted(t, grid-window, side='right')
    hi = np.searchsorted(t, grid, side='right')
    for k, (a, b) in enumerate(zip(lo, hi)):
        if b > a:
            y[k] = np.median(f[a:b], axis=0)
    return y


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows, spectra = [], {}
    for rid in RUNS:
        w, bag = load(rid)
        for robot in ROBOTS:
            t, f = w[robot+'_t'], w[robot+'_world']
            grid = np.arange(t[0]+1., t[-1], .01)
            dense = np.stack([np.interp(grid, t, f[:, i]) for i in range(3)], 1)
            mv = moving(grid, bag)
            # Exclude grid points inside sensor gaps > 0.1 s from scoring.
            right = np.searchsorted(t, grid).clip(1, len(t)-1)
            ok = t[right]-t[right-1] <= .1
            spec = {}
            for name, m in (('moving', mv), ('still', ~mv)):
                seg = dense[m]-dense[m].mean(0)
                fr, p = welch(seg, fs=100, nperseg=512, axis=0)
                p = p.sum(1); total = np.trapz(p, fr)
                spec[name] = dict(rms_n=float(np.sqrt(total)), band_share={f'{a}-{b}': float(np.trapz(p[(fr >= a) & (fr < b)], fr[(fr >= a) & (fr < b)])/total) for a, b in BANDS})
            spectra[f'{rid}_{robot}'] = spec
            refs = {fc: sosfiltfilt(butter(4, fc, fs=100, output='sos'), dense, axis=0) for fc in REFERENCES_HZ}
            methods = {('median_0.5s',): (trailing_median(t, f, grid), None)}
            for cand in CANDIDATES:
                y, flt = replay(t, f, grid, cand)
                methods[(cand['cutoff_hz'], cand['order'], cand['hampel'])] = (y, flt)
            for key, (y, flt) in methods.items():
                good = ok & np.isfinite(y).all(1)
                row = dict(run=rid, robot=robot, split='development' if rid in DEVELOPMENT else 'validation',
                           method=key[0] if len(key) == 1 else f'bw{key[1]}_{key[0]:g}Hz{"_hampel" if key[2] else ""}',
                           delay_s=None if flt is None else round(flt.delay_s(), 4),
                           spikes=None if flt is None else flt.spikes, resets=None if flt is None else flt.resets)
                for fc, ref in refs.items():
                    e = np.linalg.norm(y-ref, axis=1)
                    row[f'rms_err_moving_ref{fc:g}'] = float(np.sqrt(np.mean(e[good & mv]**2)))
                    row[f'p99_err_moving_ref{fc:g}'] = float(np.percentile(e[good & mv], 99))
                still = good & ~mv
                row['still_ripple_n'] = float(np.sqrt(np.mean(np.sum((y[still]-y[still].mean(0))**2, 1)))) if still.sum() > 100 else None
                rows.append(row)
    methods = sorted({r['method'] for r in rows})
    summary = {}
    for split in ('development', 'validation'):
        for m in methods:
            sel = [r for r in rows if r['method'] == m and r['split'] == split]
            summary.setdefault(m, {})[split] = {k: float(np.median([r[k] for r in sel])) for k in sel[0]
                                                if k.startswith(('rms_err', 'p99_err'))}
            summary[m]['delay_s'] = sel[0]['delay_s']
    choice = min((m for m in methods if m != 'median_0.5s'),
                 key=lambda m: np.mean([summary[m]['development'][f'rms_err_moving_ref{fc:g}'] for fc in REFERENCES_HZ]))
    report = dict(choice=choice, choice_rule='lowest mean development moving RMS error over both references',
                  summary=summary, spectra=spectra, rows=rows)
    (OUT / 'report.json').write_text(json.dumps(report, indent=1))
    print('method'.ljust(24), 'delay_s', ' dev_ref1 dev_ref2 | val_ref1 val_ref2 | val_p99_ref2')
    for m in sorted(methods, key=lambda m: summary[m]['development']['rms_err_moving_ref2']):
        s = summary[m]
        print(m.ljust(24), str(s['delay_s']).ljust(7), ' %.2f     %.2f     | %.2f     %.2f     | %.2f' % (
            s['development']['rms_err_moving_ref1'], s['development']['rms_err_moving_ref2'],
            s['validation']['rms_err_moving_ref1'], s['validation']['rms_err_moving_ref2'], s['validation']['p99_err_moving_ref2']))
    print('choice:', choice, '->', OUT / 'report.json')


if __name__ == '__main__':
    main()
