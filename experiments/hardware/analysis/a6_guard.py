#!/usr/bin/env python3
"""A6. Stretch guard: what it costs and buys (docs/fabric-analysis-procedure.md §8 A6). `fabric_run.sh paper a6 run`:

  1. Raw spans per grip pair (M13) from unclamped grips: robots from twin.npz corners 0/1 (TF, never moved by the twin),
     hands from /fabric/hand_states (fused, before the twin's reach clamp); 30 Hz, glove jumps dropped (v_jump),
     median-filtered (w_med). Excess = span - rest length; time above (rest - guard slack) and above rest; peaks.
     Check: bag spans agree with twin.npz spans whenever the twin did not clamp.
  2. Wrist force change (M20): |calibrated force - its median over the 2 s before the bridge armed|, per robot (relative
     only: gate H5 open, absolute forces unverified).
  3. Layers: CBF only (E4 guard off), both (E4 guard on, E3 CBF on, E5), guard only (E3 CBF off): M13, M20, M2, M5, M10.
  4. Over-stretch episodes: a robot-hand span beyond rest + delta for at least 0.5 s (delta 1, 2, 3 cm: grip error).
Outputs: spans.csv, force.csv, layers.csv, layers.pdf.
"""
import argparse
import csv
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'a6'
DELTAS = (.01, .02, .03)


def layer(r):
    if r.experiment == 'E4' and not r.guard:
        return 'CBF only'
    if not r.cbf:
        return 'guard only'
    return 'both'


def raw_spans(run, p=metrics.P):
    """30 Hz grid (s), spans (G, 5) in hwdata.PAIRS order from raw grips, and the twin's own spans on the same grid."""
    ct, cq = hwdata.corners(run)
    b = hwdata.bag(run)
    w = int(round(p.w_med_sec * p.rate)) | 1
    t0, t1 = max(ct[0], b['hands_t'][0]), min(ct[-1], b['hands_t'][-1])
    grid, robots = hwdata.resample(ct, cq[:, :2], p.rate, t0, t1)
    hands = np.zeros((len(grid), 2, 3))
    for i in range(2):     # bag hands: 0 left, 1 right -> corners 3 (left), 2 (right)
        ok = np.isfinite(b['hands'][:, i, 0])
        g2, h = hwdata.resample(b['hands_t'][ok], b['hands'][ok, i], p.rate, t0, t1)
        h = hwdata.drop_jumps(g2, h, p.v_jump)
        hands[:, i] = hwdata.median_filter(h, w)[:len(grid)]
    grips = np.concatenate([robots, hands[:, 1:2], hands[:, 0:1]], axis=1)   # 0 Blue, 1 Silver, 2 right, 3 left
    _, tq = hwdata.resample(ct, cq, p.rate, t0, t1)
    spans = np.stack([np.linalg.norm(grips[:, i] - grips[:, j], axis=1) for i, j in hwdata.PAIR_CORNERS.values()], 1)
    twin_spans = np.stack([np.linalg.norm(tq[:, i] - tq[:, j], axis=1) for i, j in hwdata.PAIR_CORNERS.values()], 1)
    return grid, spans, twin_spans


def force_change(run):
    b = hwdata.bag(run)
    out = {}
    for robot in ('blue', 'silver'):
        arm_t, arm = b[f'arm_{robot}_t'], b[f'arm_{robot}']
        on = arm_t[arm > .5]
        t, f = b[f'ft_{robot}_t'], b[f'ft_{robot}'][:, :3]
        if not len(on) or not len(t):
            out[robot] = None
            continue
        base = (t >= on[0] - 2) & (t < on[0])
        if base.sum() < 10:
            out[robot] = None
            continue
        out[robot] = (t, np.linalg.norm(f - np.median(f[base], axis=0), axis=1))
    return out


def run_one(rid):
    run = catalog.BY_ID[rid]
    iv = hwdata.deadman_intervals(run)
    grid, spans, twin_spans = raw_spans(run)
    win = hwdata.in_intervals(grid, iv)
    rest = hwdata.rest_lengths(run)
    slack = hwdata.guard_slack(run)
    row = dict(run=run.id, label=run.label, layer=layer(run), seconds=round(win.sum() / metrics.P.rate, 1))
    for k, pr in enumerate(hwdata.PAIRS):
        x = spans[win, k] - rest[pr]
        ok = np.isfinite(x)
        row[f'{pr}_valid'] = float(ok.mean()) if len(ok) else np.nan
        x = x[ok]
        row[f'{pr}_excess_p95_cm'] = 100 * float(np.percentile(x, 95)) if len(x) else np.nan
        row[f'{pr}_excess_max_cm'] = 100 * float(x.max()) if len(x) else np.nan
        row[f'{pr}_above_limit'] = float((x > -slack[pr]).mean()) if len(x) else np.nan
        row[f'{pr}_above_rest'] = float((x > 0).mean()) if len(x) else np.nan
        # agreement with the twin's spans where the twin did not clamp (twin span below rest*1.002 - 1 mm)
        tw = twin_spans[win, k]
        m = np.isfinite(spans[win, k]) & (tw < rest[pr] * 1.002 - .001)
        row[f'{pr}_bag_minus_twin_mm_p50'] = 1e3 * float(np.median(spans[win, k][m] - tw[m])) if m.sum() > 30 else np.nan
    hand_pairs = ('02', '13', '03', '12')
    exc = np.stack([spans[:, hwdata.PAIRS.index(pr)] - rest[pr] for pr in hand_pairs], 1)
    worst = np.nanmax(np.where(np.isfinite(exc), exc, -np.inf), axis=1)
    for d in DELTAS:
        bad = win & (worst > d)
        eps = [(s, e) for s, e in runs_of(grid, bad, metrics.P.merge_gap) if e - s >= .5]
        row[f'overstretch_{int(100 * d)}cm_episodes'] = len(eps)
        row[f'overstretch_{int(100 * d)}cm_seconds'] = round(sum(e - s for s, e in eps), 2)
    fc = force_change(run)
    for robot, v in fc.items():
        if v is None:
            row[f'force_{robot}_p50_n'] = row[f'force_{robot}_p95_n'] = row[f'force_{robot}_max_n'] = np.nan
            continue
        t, f = v
        m = hwdata.in_intervals(t, iv)
        row[f'force_{robot}_p50_n'] = float(np.median(f[m])) if m.any() else np.nan
        row[f'force_{robot}_p95_n'] = float(np.percentile(f[m], 95)) if m.any() else np.nan
        row[f'force_{robot}_max_n'] = float(f[m].max()) if m.any() else np.nan
    u = metrics.updates(run)
    fr = metrics.frames(run)
    cm = u['commanded']
    row.update(m5=float(u['m5'][cm].mean()), m7=float(u['m7'][cm].mean()), m10=float(u['m10'][cm].mean()),
               m2_frames=int((np.nan_to_num(fr['inside_n'][fr['window']]) >= 3).sum()),
               real_p5_cm=100 * float(np.nanpercentile(fr['real_clear'][fr['window']], 5)))
    return row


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


def run(a):
    runs = catalog.closed_loop()
    with ProcessPoolExecutor(a.workers) as pool:
        rows = list(pool.map(run_one, [r.id for r in runs]))
    write_csv(OUT / 'spans.csv', rows)
    summ = []
    for lay in ('CBF only', 'both', 'guard only'):
        sel = [r for r in rows if r['layer'] == lay]
        if not sel:
            continue
        m = lambda k: float(np.nanmedian([r[k] for r in sel]))   # noqa: E731
        hand_above_rest = [np.nanmax([r[f'{p}_above_rest'] for p in ('02', '13', '03', '12')]) for r in sel]
        summ.append(dict(layer=lay, runs=len(sel),
                         hand_pair_above_rest_share=float(np.median(hand_above_rest)),
                         excess_p95_02_cm=m('02_excess_p95_cm'), excess_p95_13_cm=m('13_excess_p95_cm'),
                         overstretch_2cm_s=m('overstretch_2cm_seconds'), force_blue_p95_n=m('force_blue_p95_n'),
                         force_silver_p95_n=m('force_silver_p95_n'), m2_frames=m('m2_frames'), real_p5_cm=m('real_p5_cm'),
                         cbf_active=m('m5'), guard_active=m('m7'), wall_clip=m('m10')))
    write_csv(OUT / 'layers.csv', summ)
    for s in summ:
        print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in s.items()}))
    agree = [r[f'{p}_bag_minus_twin_mm_p50'] for r in rows for p in ('02', '13')]
    print(f'bag vs twin spans where the twin did not clamp (pairs 02, 13): median {np.nanmedian(agree):+.1f} mm, '
          f'range {np.nanmin(agree):+.1f} .. {np.nanmax(agree):+.1f} mm')
    figure(rows)
    write_provenance(OUT, step='a6 run', params=dict(deltas=DELTAS, v_jump=metrics.P.v_jump, w_med=metrics.P.w_med_sec),
                     runs=runs)


def figure(rows):
    sys.path.insert(0, str(catalog.REPO / 'experiments/sim_eval/analysis'))
    import plotstyle as ps
    import matplotlib.pyplot as plt
    ps.setup()
    fig, ax = plt.subplots(figsize=(ps.SINGLE_COLUMN, 2.5))
    for k, lay in enumerate(('CBF only', 'both', 'guard only')):
        sel = [r for r in rows if r['layer'] == lay]
        x = [max(r['02_excess_p95_cm'], r['13_excess_p95_cm']) for r in sel]
        y = [r['real_p5_cm'] for r in sel]
        ax.scatter(x, y, s=12, marker=ps.MARKERS[k], color=ps.SERIES[k], label=f'{lay} (n={len(sel)})')
    ax.axhline(0, color=ps.INK, lw=.5)
    ax.axvline(0, color=ps.INK, lw=.5)
    ax.axvline(-3.5, color=ps.MUTED, lw=.6, ls=':')
    ax.set_xlabel('robot-hand span beyond rest, p95 (cm)')
    ax.set_ylabel('real clearance p5 (cm)')
    ax.legend(fontsize=6)
    fig.tight_layout()
    for ext in ('pdf', 'png'):
        fig.savefig(OUT / f'layers.{ext}', dpi=200)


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
    ap.add_argument('step', choices=['run'])
    ap.add_argument('--workers', type=int, default=5)
    a = ap.parse_args()
    run(a)


if __name__ == '__main__':
    main()
