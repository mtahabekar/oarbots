#!/usr/bin/env python3
"""A8. Prediction and timing (docs/fabric-analysis-procedure.md §8 A8). `fabric_run.sh paper a8 <step>`:

  timing     per closed-loop run: twin frame time p50/p95, CBF time p95, lag, skipped and stale-grip frames (status log),
             CBF controller and QP time (CBF log); the latency chain per stage: depth observation age per camera (bag
             receive - capture stamp), glove observation and fused hand-state age, estimator received - measurement, the
             twin's delay, the CBF period, and the measured hand-to-robot follow lag (M16): timing.csv, latency_chain.json
  prediction GPU: scripts/hw/prediction_eval.py (fabric_run.sh prediction-eval) on every closed-loop run without
             its output, then prediction[_<tag>].csv (error at 0.1, 0.33, 1 s). --future-grips recorded (oracle
             input, the first run) | hold | constant_velocity (causal); --commanded: deadman-on windows only
  deadline   did the twin keep its 60 Hz schedule in the commanded window? Per-frame compute times are not logged (the
             status log keeps a rolling p95 of the last 600 frames every 0.5 s), so two measures: (i) lateness of each
             recorded twin state (15 Hz): recorder receive time - state stamp - the configured delay. On schedule it
             lies in [0, one frame) + compute + transport, because the twin steps until it is within one frame of
             (now - delay); beyond two frames (33.3 ms) the twin was at least one whole frame behind; (ii) the share of
             status records whose rolling frame-time p95 exceeds the 16.7 ms budget (more than 5 % of the last 10 s of
             frames over budget), and stall skips (> 0.5 s behind, counted by the node) inside the window:
             deadline.csv, deadline.json
"""
import argparse
import csv
import json
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'a8'


def ages(run):
    """Receive - stamp (s) of glove observations per camera and of fused hand states (one bag pass, cached)."""
    cache = hwdata.cache_dir(run) / 'ages.npz'
    if cache.exists():
        return dict(np.load(cache))
    topics = ('/nuc/fabric/gloves', '/oarbot_blue/azure_kinect/fabric/gloves', '/oarbot_silver/azure_kinect/fabric/gloves',
              '/fabric/hand_states')
    acc = {t: [] for t in topics}
    for topic, m, ts in hwdata.bag_reader(run, topics):
        if topic == '/fabric/hand_states' and not m.hands:
            continue
        if topic.endswith('gloves') and not m.hands:
            continue
        acc[topic].append(ts - hwdata.stamp(m.header))
    out = {'gloves_nuc': np.array(acc[topics[0]]), 'gloves_blue': np.array(acc[topics[1]]),
           'gloves_silver': np.array(acc[topics[2]]), 'hands': np.array(acc[topics[3]])}
    np.savez(cache, **out)
    return out


def q(x, p):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    return float(np.percentile(x, p)) if len(x) else np.nan


def timing_one(rid):
    run = catalog.BY_ID[rid]
    s = hwdata.status_log(run)
    c = hwdata.cbf(run)
    on = np.nan_to_num(hwdata.status_log(run, keys=('commands_enabled',))['commands_enabled']) > .5
    b = hwdata.bag(run)
    a = ages(run)
    row = dict(run=run.id, label=run.label,
               frame_ms_p50=q(s['frame_ms_p50'][on], 50), frame_ms_p95=q(s['frame_ms_p95'][on], 50),
               frame_ms_p95_max=q(s['frame_ms_p95'][on], 100), cbf_ms_p95=q(s['cbf_ms_p95'][on], 50),
               lag_ms=1e3 * q(s['lag_sec'][on], 50), skipped_frames=q(s['skipped_frames'], 100),
               stale_grip_frames=q(s['stale_grip_frames'], 100),
               controller_ms_p50=q(c['controller_ms'][c['enabled']], 50), controller_ms_p95=q(c['controller_ms'][c['enabled']], 95),
               qp_ms_p95=q(c['qp_ms'][c['enabled']], 95))
    for cam in ('nuc', 'blue', 'silver'):
        age = b[f'obs_{cam}_v'] - b[f'obs_{cam}_t']
        row[f'depth_age_{cam}_ms_p50'] = 1e3 * q(age, 50)
        row[f'depth_age_{cam}_ms_p95'] = 1e3 * q(age, 95)
        row[f'glove_age_{cam}_ms_p50'] = 1e3 * q(a[f'gloves_{cam}'], 50)
    row['hand_state_age_ms_p50'] = 1e3 * q(a['hands'], 50)
    row['hand_state_age_ms_p95'] = 1e3 * q(a['hands'], 95)
    est = hwdata.data_file(run, 'estimate.npz', required=False)
    if est is not None:
        e = np.load(est)
        use = ~e['predicted']
        lat = (e['received_ns'][use] - e['measurement_ns'][use]) / 1e6
        row['estimator_latency_ms_p50'] = q(lat, 50)
        row['estimator_latency_ms_p95'] = q(lat, 95)
    g, speed, vel = metrics.corner_speeds(run)
    w = hwdata.in_intervals(g + hwdata.delay_sec(run), hwdata.deadman_intervals(run))
    lag = metrics.follow_lag(g[w], vel[w]) if w.sum() > 300 else [np.nan, np.nan]
    row.update(follow_lag_blue_s=lag[0], follow_lag_silver_s=lag[1], twin_delay_s=hwdata.delay_sec(run),
               cbf_period_ms=1e3 * float(np.median(np.diff(c['t'][c['enabled']]))) if c['enabled'].sum() > 2 else np.nan)
    return row


def timing(a):
    runs = catalog.closed_loop()
    with ProcessPoolExecutor(a.workers) as pool:
        rows = list(pool.map(timing_one, [r.id for r in runs]))
    write_csv(OUT / 'timing.csv', rows)
    med = lambda k: float(np.nanmedian([r.get(k, np.nan) for r in rows]))   # noqa: E731
    rng = lambda k: [float(np.nanmin([r.get(k, np.nan) for r in rows])), float(np.nanmax([r.get(k, np.nan) for r in rows]))]  # noqa: E731
    chain = {k: dict(median=med(k), range=rng(k)) for k in rows[0] if k not in ('run', 'label')}
    (OUT / 'latency_chain.json').write_text(json.dumps(chain, indent=1, default=float))
    for k, v in chain.items():
        print(f"{k:28s} median {v['median']:8.2f}  range {v['range'][0]:.2f} .. {v['range'][1]:.2f}")
    figure(chain)
    write_provenance(OUT, step='a8 timing', runs=runs)


def figure(chain):
    sys.path.insert(0, str(catalog.REPO / 'experiments/sim_eval/analysis'))
    import plotstyle as ps
    import matplotlib.pyplot as plt
    ps.setup()
    stages = [('glove → hand state', chain['hand_state_age_ms_p50']['median']),
              ('depth (overhead) age', chain['depth_age_nuc_ms_p50']['median']),
              ('estimator latency', chain.get('estimator_latency_ms_p50', {}).get('median', np.nan)),
              ('twin delay', 1e3 * chain['twin_delay_s']['median']),
              ('CBF period', chain['cbf_period_ms']['median']),
              ('CBF compute p95', chain['controller_ms_p95']['median']),
              ('hand → robot follow lag (measured)', 1e3 * np.nanmean([chain['follow_lag_blue_s']['median'],
                                                                         chain['follow_lag_silver_s']['median']]))]
    fig, ax = plt.subplots(figsize=(ps.SINGLE_COLUMN, 2.2))
    y = np.arange(len(stages))[::-1]
    ax.barh(y, [s[1] for s in stages], color=[ps.SERIES[0]] * 6 + [ps.SERIES[1]], height=.6)
    for yi, (name, v) in zip(y, stages):
        ax.text(v + 8, yi, f'{v:.0f} ms', va='center', fontsize=6, color=ps.INK2)
    ax.set_yticks(y, [s[0] for s in stages])
    ax.set_xlabel('ms (run medians)')
    fig.tight_layout()
    for ext in ('pdf', 'png'):
        fig.savefig(OUT / f'latency_chain.{ext}', dpi=200)


def prediction(a):
    """Prediction error at 0.1 / 0.33 / 1 s. --future-grips recorded (default) is the oracle-input conditional replay
    (the twin is driven by the grips measured later); hold and constant_velocity use only the grips up to the start
    (causal at the twin's delayed time). --commanded keeps only starts whose horizon lies in a deadman-on window (the
    first run used starts over the whole recording, idle time included). Outputs prediction[_<tag>].csv and
    prediction_summary[_<tag>].json, tag = <mode>[_cmd]."""
    runs = catalog.closed_loop()
    tag = ('' if a.future_grips == 'recorded' else a.future_grips) + ('_cmd' if a.commanded else '')
    tag = tag.lstrip('_')
    name = 'prediction_eval' + (f'_{tag}' if tag else '') + '.json'
    for r in runs:
        if (r.folder / name).exists() and not a.force:
            continue
        cmd = [str(catalog.REPO / 'scripts/hw/fabric_run.sh'), 'prediction-eval', str(r.folder),
               '--future-grips', a.future_grips]
        if tag:
            cmd += ['--tag', tag]
        if a.commanded:
            cmd += ['--intervals'] + [f'{lo:.3f}:{hi:.3f}' for lo, hi in hwdata.deadman_intervals(r)]
        print('$', ' '.join(cmd), flush=True)
        subprocess.run(cmd, check=False)
    from scipy.stats import wilcoxon
    rows = []
    for r in runs:
        p = r.folder / name
        if not p.exists():
            continue
        d = json.loads(p.read_text())
        row = dict(run=r.id, label=r.label, starts=d.get('starts'), future_grips=d.get('future_grips', 'recorded'),
                   window=d.get('window_policy', 'entire_recording_not_deadman_gated'))
        for h, res in d['results'].items():
            for m, cams in res.items():
                s = (cams or {}).get('all') or {}
                for k in ('median_mm', 'p95_abs_mm', 'rms_tanh50_mm'):
                    row[f'{h}s_{m}_{k}'] = s.get(k)
        rows.append(row)
    suffix = f'_{tag}' if tag else ''
    write_csv(OUT / f'prediction{suffix}.csv', rows)
    summary = dict(future_grips=a.future_grips, commanded_only=a.commanded,
                   meaning='oracle-input conditional replay' if a.future_grips == 'recorded'
                   else 'causal boundary input (samples up to the start only)')
    for h in ('0.1', '0.33', '1.0'):
        for m in ('model', 'hold', 'live'):
            x = [r.get(f'{h}s_{m}_rms_tanh50_mm') for r in rows]
            x = np.array([v for v in x if v is not None], float)
            summary[f'{h} s {m} rms_tanh50 (median over runs)'] = float(np.median(x)) if len(x) else None
        for a_, b_ in (('model', 'hold'), ('model', 'live')):
            dd = np.array([r[f'{h}s_{a_}_rms_tanh50_mm'] - r[f'{h}s_{b_}_rms_tanh50_mm'] for r in rows
                           if r.get(f'{h}s_{a_}_rms_tanh50_mm') is not None and r.get(f'{h}s_{b_}_rms_tanh50_mm') is not None])
            if len(dd) >= 3:
                summary[f'{h} s {a_} - {b_}'] = dict(n=len(dd), median=float(np.median(dd)), better=int((dd < 0).sum()),
                                                     p=float(wilcoxon(dd).pvalue))
    (OUT / f'prediction_summary{suffix}.json').write_text(json.dumps(summary, indent=1))
    for k, v in summary.items():
        print(f'{k:42s} {v}')
    write_provenance(OUT, step=f'a8 prediction {tag or "recorded"}', params=dict(future_grips=a.future_grips,
                     commanded=a.commanded), runs=runs)


FRAME_DT = 1 / 60.   # fabric_twin cloth.TwinSpec.frame_dt (not overridden in any run's twin.yaml)


def deadline_one(rid):
    run = catalog.BY_ID[rid]
    tw = hwdata.twin(run)
    d = hwdata.delay_sec(run)
    stamp = tw['times_ns'] / 1e9
    late = (tw['received_ns'] - tw['times_ns']) / 1e9 - d
    dm = hwdata.deadman_intervals(run)
    w = hwdata.in_intervals(stamp + d, dm)        # commanded window at the send time (stamp + delay), as A2/coverage
    s = hwdata.status_log(run)
    ws = hwdata.in_intervals(s['t'], dm)
    sk = s['skipped_frames'][ws]
    x = late[w]
    return dict(run=run.id, label=run.label, states=int(w.sum()),
                late_ms_p50=1e3 * q(x, 50), late_ms_p95=1e3 * q(x, 95), late_ms_p99=1e3 * q(x, 99),
                late_ms_max=1e3 * q(x, 100),
                share_late_over_1_frame=float(np.mean(x > FRAME_DT)) if len(x) else np.nan,
                share_late_over_2_frames=float(np.mean(x > 2 * FRAME_DT)) if len(x) else np.nan,
                status_records=int(ws.sum()),
                share_rolling_p95_over_budget=float(np.nanmean(s['frame_ms_p95'][ws] > 1e3 * FRAME_DT)) if ws.sum() else np.nan,
                stall_skipped_frames=float(np.nanmax(sk) - np.nanmin(sk)) if np.isfinite(sk).sum() > 1 else np.nan)


def deadline(a):
    runs = catalog.closed_loop()
    with ProcessPoolExecutor(a.workers) as pool:
        rows = list(pool.map(deadline_one, [r.id for r in runs]))
    write_csv(OUT / 'deadline.csv', rows)
    keys = [k for k in rows[0] if k not in ('run', 'label')]
    summ = dict(meaning='lateness = recorder receive - twin state stamp - configured delay, commanded window; on '
                        'schedule it lies in [0, one frame) + compute + transport; over two frames (33.3 ms) the twin '
                        'was at least one whole frame behind. Rolling p95 over budget = more than 5 % of the last '
                        '600 frames above 16.7 ms',
                frame_ms=1e3 * FRAME_DT, runs=len(rows),
                **{k: dict(median=float(np.nanmedian([r[k] for r in rows])),
                           range=[float(np.nanmin([r[k] for r in rows])), float(np.nanmax([r[k] for r in rows]))])
                   for k in keys},
                pooled_share_late_over_2_frames=float(sum(r['share_late_over_2_frames'] * r['states'] for r in rows
                                                          if r['states']) / max(sum(r['states'] for r in rows), 1)),
                runs_with_stall_skips=int(sum((r['stall_skipped_frames'] or 0) > 0 for r in rows
                                              if np.isfinite(r['stall_skipped_frames']))))
    (OUT / 'deadline.json').write_text(json.dumps(summ, indent=1, default=float))
    print(json.dumps(summ, indent=1, default=float))
    write_provenance(OUT, step='a8 deadline', params=dict(frame_dt=FRAME_DT), runs=runs)


def flatten(d, p=''):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(flatten(v, f'{p}{k}.'))
        else:
            out[p + k] = v
    return out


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
    ap.add_argument('step', choices=['timing', 'prediction', 'deadline'])
    ap.add_argument('--workers', type=int, default=5)
    ap.add_argument('--force', action='store_true')
    ap.add_argument('--future-grips', choices=['recorded', 'hold', 'constant_velocity'], default='recorded')
    ap.add_argument('--commanded', action='store_true', help='starts inside deadman-on windows only')
    a = ap.parse_args()
    dict(timing=timing, prediction=prediction, deadline=deadline)[a.step](a)


if __name__ == '__main__':
    main()
