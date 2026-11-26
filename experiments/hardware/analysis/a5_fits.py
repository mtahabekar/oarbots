#!/usr/bin/env python3
"""A5. Fit repeatability, E1 (docs/fabric-analysis-procedure.md §8 A5). `fabric_run.sh paper a5 <step>`:

  refit      GPU, optional: the 14:05 still-hold fits (warmup_10_0.1_113825, warmup_10_10_121921: static_fit_8x6_point,
             x0.034 each, used by `table`) had no bending stage; this re-runs them with fit-apply's procedure (grips,
             stretch, bending) against the E1 reference cell, writing <run>/a5_refit/result.json; nothing is applied.
  gripcheck  GPU: grip-check (held-out hand-cue error of the fitted grips) on every fit-apply warm-up without one, each
             against the cell the fit saw (<run>/fit_apply/cell_before/twin.yaml)
  refit-twinstart  GPU: the six fit-apply warm-ups refitted as fit-apply ran them but with --start-from twin
  starttest  CPU, after experiments/hardware/analysis/queue_audit_gpu.sh: the six fit-apply warm-ups refitted with
             `static-fit --start-from twin` (<run>/refit_twinstart/result.json; same cell, numerics, ranges and stages as
             fit-apply, nothing applied) against their recorded sag-start fits. The simulation re-run R2 (25 Nov) found the
             sag start biases stretch soft (truth x1 -> x0.2-0.4) and leaves stretch only a lower bound from a twin start;
             this checks whether the hardware stretch values (x0.034-0.041) carry the same bias. starttest.csv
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


FIT_APPLY = ['warmup_1_1_135705', 'warmup_1_1_155730'] + [d['warmup'] for d in catalog.DISTORTIONS.values()]


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)


def refit_twinstart(a):
    """GPU: each fit-apply warm-up refitted exactly as fit-apply ran it (its own cell_before/twin.yaml and numerics,
    grips + stretch + bending, the same stretch range) but with --start-from twin; writes <run>/refit_twinstart/."""
    for w in FIT_APPLY:
        run = catalog.BY_NAME[w]
        cell = run.folder / 'fit_apply/cell_before/twin.yaml'
        if (run.folder / 'refit_twinstart/result.json').exists() and not a.force:
            print(f'{run.id}: refit_twinstart exists (--force to redo)')
            continue
        cx, cy, ss, it, _, _ = sheet_numerics(cell)
        distorted = w in [d['warmup'] for d in catalog.DISTORTIONS.values()]
        cmd = [str(FABRIC_RUN), 'static-fit', str(run.folder), '--config', str(cell), '--override', f'cells_x={cx}',
               f'cells_y={cy}', f'substeps={ss}', f'iterations={it}', '--tag', 'refit_twinstart', '--bend',
               '--stretch-range', '-2.5', '1.5' if distorted else '0.5', '--start-from', 'twin']
        print('$', ' '.join(cmd), flush=True)
        subprocess.run(cmd, check=False)


def starttest(a):
    rows = []
    for w in FIT_APPLY:
        run = catalog.BY_NAME[w]
        sag, tw = run.folder / 'fit_apply/result.json', run.folder / 'refit_twinstart/result.json'
        if not sag.exists() or not tw.exists():
            print(f'{w}: missing {"sag" if not sag.exists() else "twin-start"} fit')
            continue
        r = dict(warmup=w, distortion=next((d for d, i in catalog.DISTORTIONS.items() if i['warmup'] == w), 'E1'))
        for name, f in (('sag', sag), ('twin', tw)):
            d = json.loads(f.read_text())
            st, be = d.get('stretch', {}), d.get('bend', {})
            r[f'{name}_stretch_log10'] = round(float(st.get('values', {}).get('stretch', np.nan)), 3)
            r[f'{name}_stretch_cost_mm'] = round(float(st.get('cost_mm', np.nan)), 2)
            r[f'{name}_stretch_start_cost_mm'] = round(float(st.get('start_cost_mm', np.nan)), 2)
            table = next((h['table'] for h in st.get('history', []) if 'table' in h), None)
            if table:      # flatness: range of log10 values within 1 mm of the best cost
                best = min(table.values())
                near = [float(k) for k, v in table.items() if v <= best + 1.]
                r[f'{name}_stretch_within_1mm_log10'] = [round(min(near), 3), round(max(near), 3)]
            r[f'{name}_bend_verdict'] = be.get('verdict')
            r[f'{name}_bend_log10'] = round(float(be.get('values', {}).get('bend', np.nan)), 3)
            r[f'{name}_bend_interval_log10'] = be.get('consistent_log10')
            r[f'{name}_grip_cost_mm'] = round(float(d.get('grips', {}).get('cost_mm', np.nan)), 2)
        r['stretch_twin_minus_sag_log10'] = round(r['twin_stretch_log10'] - r['sag_stretch_log10'], 3)
        rows.append(r)
    write_csv(OUT / 'starttest.csv', rows)
    for r in rows:
        print(f"{r['warmup']:22s} {r['distortion']:8s} stretch log10 sag {r['sag_stretch_log10']:+.3f} twin "
              f"{r['twin_stretch_log10']:+.3f} (within 1 mm: sag {r.get('sag_stretch_within_1mm_log10')}, twin "
              f"{r.get('twin_stretch_within_1mm_log10')}); bend sag {r['sag_bend_verdict']} {r['sag_bend_log10']:+.3f}, "
              f"twin {r['twin_bend_verdict']} {r['twin_bend_log10']:+.3f}")
    write_provenance(OUT, step='a5 starttest', runs=[catalog.BY_NAME[w] for w in FIT_APPLY])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['refit', 'gripcheck', 'table', 'refit-twinstart', 'starttest'])
    ap.add_argument('--force', action='store_true')
    a = ap.parse_args()
    dict(refit=refit, gripcheck=gripcheck, table=table, starttest=starttest)[a.step.replace('-', '_')](a) \
        if a.step != 'refit-twinstart' else refit_twinstart(a)


if __name__ == '__main__':
    main()
