#!/usr/bin/env python3
"""A5. Fit repeatability, E1 (docs/fabric-analysis-procedure.md §8 A5). `fabric_run.sh paper a5 <step>`:

  refit      GPU, optional: the 14:05 still-hold fits (warmup_10_0.1_113825, warmup_10_10_121921: static_fit_8x6_point,
             x0.034 each, used by `table`) had no bending stage; this re-runs them with fit-apply's procedure (grips,
             stretch, bending) against the E1 reference cell, writing <run>/a5_refit/result.json; nothing is applied.
  gripcheck  GPU: grip-check (held-out hand-cue error of the fitted grips) on every fit-apply warm-up without one, each
             against the cell the fit saw (<run>/fit_apply/cell_before/twin.yaml)
  table      fits.csv (stretch absolute and x nominal 30000, grip offsets per corner, bending verdict and bounds, cost
             start -> fitted, fit time, held-out check) and the spread across fits (median, range, coefficient of
             variation; all, then without D3 with the reason); fits.pdf
"""
import argparse
import csv
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'a5'
NOMINAL_STRETCH = 30000.
MORNING = ['warmup_10_0.1_113825', 'warmup_10_10_121921']
REFERENCE_CELL = catalog.BY_NAME['warmup_1_1_155730'].folder / 'fit_apply/cell_before/twin.yaml'
FABRIC_RUN = catalog.REPO / 'scripts/hw/fabric_run.sh'


def sheet_numerics(cfg):
    s = yaml.safe_load(Path(cfg).read_text())['sheet']
    return s['cells_x'], s['cells_y'], s['substeps'], s['iterations'], float(s['stretch'][0]), float(s['bend'][0])


def refit(a):
    cx, cy, ss, it, _, _ = sheet_numerics(REFERENCE_CELL)
    for name in MORNING:
        run = catalog.BY_NAME[name]
        if (run.folder / 'a5_refit/result.json').exists() and not a.force:
            print(f'{run.id}: a5_refit exists (--force to redo)')
            continue
        cmd = [str(FABRIC_RUN), 'static-fit', str(run.folder), '--config', str(REFERENCE_CELL), '--override',
               f'cells_x={cx}', f'cells_y={cy}', f'substeps={ss}', f'iterations={it}', '--tag', 'a5_refit', '--bend',
               '--stretch-range', '-2.5', '0.5']
        print('$', ' '.join(cmd), flush=True)
        subprocess.run(cmd, check=True)


def fit_runs():
    """Every fit: the six fit-apply warm-ups and the two morning still holds (a5_refit)."""
    out = []
    for w, f in catalog.FITS.items():
        run = catalog.BY_NAME[w]
        out.append(dict(run=run, kind='fit-apply', result=run.folder / 'fit_apply/result.json',
                        config=run.folder / 'fit_apply/cell_before/twin.yaml', role=f['role'], distortion=run.distortion))
    for w in MORNING:   # the 14:05 point-grip fits themselves (lab log 14:05-14:15), started from nominal stretch
        run = catalog.BY_NAME[w]
        out.append(dict(run=run, kind='still-hold fit 14:05 (static_fit_8x6_point)',
                        result=run.folder / 'static_fit_8x6_point/result.json', config=None,
                        role='E1 morning still hold (no bending stage)', distortion='none'))
    return out


def gripcheck(a):
    for f in fit_runs():
        if f['kind'] != 'fit-apply':
            continue
        run = f['run']
        if (run.folder / 'fit_apply/grip_check.json').exists() and not a.force:
            print(f'{run.id}: grip_check.json exists')
            continue
        cmd = [str(FABRIC_RUN), 'grip-check', str(run.folder), '--config', str(f['config'])]
        print('$', ' '.join(cmd), flush=True)
        subprocess.run(cmd, check=True)


def table(a):
    rows = []
    for f in fit_runs():
        run, res = f['run'], f['result']
        if not res.exists():
            print(f'{run.id}: no {res} ({f["kind"]})')
            continue
        r = json.loads(res.read_text())
        if f['config'] is not None:
            cx, cy, ss, it, stretch0, bend0 = sheet_numerics(f['config'])
        else:   # config not stored with the 14:05 fits: numerics from the result's override, nominal stretch start
            o = r['override']
            cx, cy, ss, it, stretch0, bend0 = o['cells_x'], o['cells_y'], o['substeps'], o['iterations'], NOMINAL_STRETCH, None
        scale = float(r['stretch_scale'])
        g, s, b = r['grips'], r['stretch'], r.get('bend') or {}
        gc = run.folder / 'fit_apply/grip_check.json'
        gcj = json.loads(gc.read_text()) if gc.exists() and f['kind'] == 'fit-apply' else {}
        row = dict(
            fit=run.name, day=run.day, kind=f['kind'], role=f['role'], distortion=f['distortion'],
            numerics=f'{cx}x{cy} {ss}x{it}', stretch_start=stretch0, stretch_fitted=round(stretch0 * scale, 1),
            x_nominal=round(stretch0 * scale / NOMINAL_STRETCH, 4), scale_vs_start=round(scale, 4),
            log10_vs_start=round(math.log10(scale), 3),
            grip_cost_start_mm=round(g['start_cost_mm'], 2), grip_cost_mm=round(g['cost_mm'], 2),
            stretch_cost_start_mm=round(s['start_cost_mm'], 2), stretch_cost_mm=round(s['cost_mm'], 2),
            stretch_sd_decades=round(float(s['sd']['stretch']), 3),
            **{f'{k}_cm': round(100 * v, 2) for k, v in g['values'].items()},
            bend_start=bend0, bend_verdict=b.get('verdict'), bend_identified=b.get('identified'),
            bend_bounded_below=b.get('bounded_below'), bend_bounded_above=b.get('bounded_above'),
            bend_within_1mm_x=None if not b else f"x{10 ** b['consistent_log10'][0]:.3g}-x{10 ** b['consistent_log10'][1]:.3g}",
            bend_scale=b.get('bend_scale'), fit_seconds=r.get('seconds'), wall_seconds=r.get('wall_seconds'),
            heldout_recorded_mm=((gcj.get('windows') or {}).get('hands:60') or {}).get('recorded (0)'),
            heldout_fitted_mm=((gcj.get('windows') or {}).get('hands:60') or {}).get('fitted'),
            still_recorded_mm=((gcj.get('windows') or {}).get('still:3') or {}).get('recorded (0)'),
            still_fitted_mm=((gcj.get('windows') or {}).get('still:3') or {}).get('fitted'))
        rows.append(row)
    OUT.mkdir(parents=True, exist_ok=True)
    with open(OUT / 'fits.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    def spread(sel):
        x = np.array([r['x_nominal'] for r in sel])
        lg = np.log10(x)
        return dict(n=len(x), median_x_nominal=round(float(np.median(x)), 4), min=round(float(x.min()), 4),
                    max=round(float(x.max()), 4), cv=round(float(x.std(ddof=1) / x.mean()), 3) if len(x) > 1 else None,
                    log10_sd=round(float(lg.std(ddof=1)), 3) if len(x) > 1 else None,
                    within_x0034_x0041=int(((x >= .034 - 5e-4) & (x <= .041 + 5e-4)).sum()))
    summary = dict(all=spread(rows), without_D3=spread([r for r in rows if r['distortion'] != 'D3']),
                   without_D3_reason='the D3 warm-up (hands +3 cm) fitted stretch x3.2 instead of the hand heights: '
                                     'hand height and stretch trade off on the still hold (A4 step 6 tests this)',
                   from_undistorted_only=spread([r for r in rows if r['distortion'] == 'none']),
                   grip_cost_improvement_mm=dict(
                       median=round(float(np.median([r['grip_cost_start_mm'] - r['grip_cost_mm'] for r in rows])), 2)),
                   bend_verdicts={r['fit']: r['bend_verdict'] for r in rows},
                   fit_seconds=dict(median=float(np.median([r['fit_seconds'] for r in rows if r['fit_seconds']])),
                                    range=[min(r['fit_seconds'] for r in rows if r['fit_seconds']),
                                           max(r['fit_seconds'] for r in rows if r['fit_seconds'])]))
    (OUT / 'summary.json').write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))
    figure(rows)
    write_provenance(OUT, step='a5 table', inputs=[f['result'] for f in fit_runs()] + [REFERENCE_CELL],
                     params=dict(nominal_stretch=NOMINAL_STRETCH))


def figure(rows):
    sys.path.insert(0, str(catalog.REPO / 'experiments/sim_eval/analysis'))
    import plotstyle as ps
    import matplotlib.pyplot as plt
    ps.setup()
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(ps.DOUBLE_COLUMN, 2.6), gridspec_kw=dict(width_ratios=[1.1, 1]))
    order = sorted(rows, key=lambda r: (r['day'], r['fit']))
    y = np.arange(len(order))
    for i, r in enumerate(order):
        col = ps.SERIES[0] if r['distortion'] == 'none' else ps.SERIES[1]
        ax.plot([r['stretch_start'] / NOMINAL_STRETCH, r['x_nominal']], [i, i], color=ps.GRID, lw=1, zorder=1)
        ax.scatter(r['stretch_start'] / NOMINAL_STRETCH, i, marker='|', color=ps.MUTED, s=40, zorder=2)
        ax.scatter(r['x_nominal'], i, color=col, marker='o' if r['distortion'] == 'none' else 's', s=22, zorder=3)
    ax.axvspan(.034, .041, color=ps.SERIES[0], alpha=.08, lw=0)
    ax.set_xscale('log')
    ax.set_yticks(y, [f"{r['fit'].replace('warmup_', '')} ({r['distortion']})" for r in order])
    ax.set_xlabel('stretch × nominal (start | → fitted)')
    ax.set_title('Stretch per fit')
    corners = [('blue', 'Blue'), ('silver', 'Silver'), ('right', 'right hand'), ('left', 'left hand')]
    for k, (c, lab) in enumerate(corners):
        vals = [[r[f'down_{c}_cm'], r[f'in_{c}_cm'], r[f'side_{c}_cm']] for r in order]
        mag = [np.linalg.norm(v) for v in vals]
        ax2.scatter(mag, y + (k - 1.5) * .15, s=14, color=ps.SERIES[k], marker=ps.MARKERS[k], label=lab)
    ax2.set_yticks(y, [''] * len(y))
    ax2.set_xlabel('fitted grip offset (cm)')
    ax2.set_title('Grip offsets per corner')
    ax2.legend(loc='lower right')
    fig.tight_layout()
    for ext in ('pdf', 'png'):
        fig.savefig(OUT / f'fits.{ext}', dpi=200)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['refit', 'gripcheck', 'table'])
    ap.add_argument('--force', action='store_true')
    a = ap.parse_args()
    dict(refit=refit, gripcheck=gripcheck, table=table)[a.step](a)


if __name__ == '__main__':
    main()
