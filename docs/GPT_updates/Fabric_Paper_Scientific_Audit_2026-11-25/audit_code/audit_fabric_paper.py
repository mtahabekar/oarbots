#!/usr/bin/env python3
"""Read-only scientific checks of the November 2026 fabric hardware analysis.

Inputs are existing CSV/NPZ results. No ROS, GPU, cache writes or hardware actions.
Permutation p-values assume exchangeable run labels; here they are exploratory
associations, since treatment assignment was not randomized. The original raw
records and original result files are never overwritten.
"""
import argparse
import csv
import hashlib
import itertools
import json
import math
import subprocess
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.stats import fisher_exact, pearsonr, rankdata, spearmanr


def read_csv(path):
    with Path(path).open(newline='') as stream:
        return list(csv.DictReader(stream))


def write_csv(path, rows):
    if not rows:
        return
    keys = list(dict.fromkeys(k for row in rows for k in row))
    with Path(path).open('w', newline='') as stream:
        writer = csv.DictWriter(stream, keys)
        writer.writeheader()
        writer.writerows(rows)


def digest(path):
    result = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            result.update(block)
    return result.hexdigest()


def exact_rank_test(groups):
    """Two-sided conditional permutation of summed within-stratum rank sums.

    Each group is (on, off). Enumerate label allocations with observed stratum
    counts; average ranks retain ties. Integer doubled ranks avoid roundoff.
    This is not a causal/randomization test without randomized assignment.
    """
    distribution = Counter({0: 1})
    observed, expected = 0, 0.
    for on, off in groups:
        values = np.r_[on, off].astype(float)
        if not len(on) or not len(off) or not np.isfinite(values).all():
            raise ValueError('Each stratum needs finite observations in both groups')
        ranks = np.rint(2 * rankdata(values)).astype(int)
        local = Counter(sum(ranks[list(ids)]) for ids in itertools.combinations(range(len(values)), len(on)))
        observed += int(ranks[:len(on)].sum())
        expected += len(on) * (len(values) + 1)
        combined = Counter()
        for a, count_a in distribution.items():
            for b, count_b in local.items():
                combined[a + b] += count_a * count_b
        distribution = combined
    total = sum(distribution.values())
    distance = abs(observed - expected)
    tail = sum(count for score, count in distribution.items() if abs(score - expected) >= distance - 1e-9)
    return dict(p=tail / total, allocations=total, doubled_rank_sum=observed,
                assumption='exchangeable labels within each stratum; exploratory for this observational session')


def conformal_order_stat(scores, alpha=.05):
    """Correct finite-sample split-conformal order statistic, with +infinity.

    The order-statistic calculation alone does not establish exchangeability,
    independence, causal availability, or valid selection of the scores.
    """
    scores = np.asarray(scores, float)
    scores = scores[np.isfinite(scores)]
    if not 0 < alpha < 1 or not len(scores):
        raise ValueError('Need finite scores and alpha in (0,1)')
    k = math.ceil((len(scores) + 1) * (1 - alpha))
    return float(np.sort(scores)[k - 1]) if k <= len(scores) else math.inf


def weighted_share(times, mask, valid, max_gap=.2):
    """Left-held sample durations; never integrate through a recording gap."""
    times = np.asarray(times, float)
    delta = np.diff(times, append=times[-1])
    weight = np.where((delta > 0) & (delta <= max_gap) & valid, delta, 0.)
    return float(np.sum(weight * mask) / weight.sum()) if weight.sum() else None


def pairs_summary(rows, metric, grouping='distortion'):
    by_run = {}
    for row in rows:
        by_run.setdefault(row['run'], {})[row['hypothesis']] = row
    diffs = []
    for rid, hypotheses in by_run.items():
        if not {'F', 'D'} <= hypotheses.keys():
            continue
        row = hypotheses['F']
        a, b = float(row[metric]), float(hypotheses['D'][metric])
        if metric == 'median_mm':
            a, b = abs(a), abs(b)
        diffs.append(dict(run=rid, group=row[grouping], metric=metric, fitted_minus_distorted_mm=a - b))
    groups = sorted({row['group'] for row in diffs})
    clustered = [dict(group=group, metric=metric, trajectories=sum(x['group'] == group for x in diffs),
                      median_difference_mm=float(np.median([x['fitted_minus_distorted_mm'] for x in diffs if x['group'] == group])))
                 for group in groups]
    return diffs, clustered


def corr(x, y):
    x, y = np.asarray(x, float), np.asarray(y, float)
    good = np.isfinite(x) & np.isfinite(y)
    if good.sum() < 3 or np.std(x[good]) == 0 or np.std(y[good]) == 0:
        return dict(n=int(good.sum()), pearson=None, spearman=None)
    return dict(n=int(good.sum()), pearson=float(pearsonr(x[good], y[good]).statistic),
                spearman=float(spearmanr(x[good], y[good]).statistic))


def run(args):
    source = args.oarbots.resolve()
    results = source / 'experiments/hardware/results/paper'
    args.output.mkdir(parents=True, exist_ok=True)
    inputs = set()

    def load(name):
        path = results / name
        inputs.add(path)
        return read_csv(path)

    primary = load('stats/primary_contact.csv')
    stat_rows = []
    for name, selected in [('pooled', primary)] + [(box, [r for r in primary if r['obstacle'] == box]) for box in ('box_1', 'box_2')]:
        on, off = [[r for r in selected if r['cbf'] == condition] for condition in ('on', 'off')]
        events_on, events_off = [sum(int(r['contact_run']) for r in cell) for cell in (on, off)]
        risk_on, risk_off = events_on / len(on), events_off / len(off)
        stat_rows.append(dict(group=name, endpoint='any_depth_in_prism_proxy', n_on=len(on), n_off=len(off),
                              events_on=events_on, events_off=events_off, risk_on=risk_on, risk_off=risk_off,
                              risk_difference_on_minus_off=risk_on - risk_off, relative_risk=risk_on / risk_off,
                              fisher_p=float(fisher_exact([[events_on, len(on)-events_on], [events_off, len(off)-events_off]]).pvalue)))
        for key in ('m2_frames', 'm2_share', 'real_p5_cm', 'hand_p95_cms'):
            a, b = [np.array([float(r[key]) for r in cell]) for cell in (on, off)]
            permutation = exact_rank_test([(a, b)])
            superiority = float(np.mean(a[:, None] > b) + .5 * np.mean(a[:, None] == b))
            stat_rows.append(dict(group=name, endpoint=key, n_on=len(a), n_off=len(b), median_on=float(np.median(a)),
                                  median_off=float(np.median(b)), median_on_minus_off=float(np.median(a)-np.median(b)),
                                  rank_biserial_on_minus_off=2*superiority-1,
                                  tie_aware_permutation_p=permutation['p'], allocations=permutation['allocations']))
    for key in ('m2_frames', 'm2_share', 'real_p5_cm', 'hand_p95_cms'):
        groups = [([float(r[key]) for r in primary if r['obstacle'] == box and r['cbf'] == 'on'],
                   [float(r[key]) for r in primary if r['obstacle'] == box and r['cbf'] == 'off']) for box in ('box_1', 'box_2')]
        stat_rows.append(dict(group='stratified_by_obstacle', endpoint=key, **exact_rank_test(groups)))
    write_csv(args.output / 'e3_associations.csv', stat_rows)

    inclusion = []
    all_on = [r for r in primary if r['cbf'] == 'on']
    extra_events = 0
    extra_runs = 0
    for name in ('live_161421', 'live_162228'):
        path = args.cache / f'2026-11-21_{name}' / 'frames.npz'
        if not path.exists():
            continue
        inputs.add(path)
        with np.load(path, allow_pickle=False) as data:
            good = data['window'] & np.isfinite(data['real_clear'])
            events = int(np.sum(data['inside_n'][good] >= 3))
            inclusion.append(dict(run=f'11-21/{name}', observed_enabled_frames=int(good.sum()), proxy_frames=events,
                                  included_in_sensitivity=bool(good.any())))
            if good.any():
                extra_runs += 1
                extra_events += int(events > 0)
    n_on = len(all_on) + extra_runs
    e_on = sum(int(r['contact_run']) for r in all_on) + extra_events
    inclusion.append(dict(run='pooled_E3_with_excluded_runs_having_exposure', n_on=n_on, events_on=e_on,
                          n_off=9, events_off=9, fisher_p=float(fisher_exact([[e_on,n_on-e_on],[9,0]]).pvalue)))
    write_csv(args.output / 'e3_inclusion_sensitivity.csv', inclusion)

    # Reconcile stale A6 activity against the corrected A2 run table. Compare
    # only E4 for guard attribution; pooling E3/E5 into both-on is confounded.
    a2 = {r['run']: r for r in load('a2/run_summary.csv') if float(r['v_act']) == .01 and float(r['d_face']) == .01}
    spans = load('a6/spans.csv')
    corrected_spans = []
    disagreements = []
    for row in spans:
        row = dict(row)
        if row['run'] in a2:
            for old, new in [('m5', 'cbf_active'), ('m7', 'guard_active'), ('m10', 'wall_clip')]:
                expected = float(a2[row['run']][new])
                if abs(float(row[old]) - expected) > 1e-10:
                    disagreements.append(dict(run=row['run'], metric=old, old=float(row[old]), corrected=expected))
                row[old] = expected
        corrected_spans.append(row)
    write_csv(args.output / 'a6_activity_corrections.csv', disagreements)
    write_csv(args.output / 'a6_spans_reconciled.csv', corrected_spans)
    e4 = {f'11-21/live_{r}' for r in ('185038', '191632', '192103', '185508', '190001')}
    layer_rows = []
    for name in ('CBF only', 'both', 'guard only'):
        sel = [r for r in corrected_spans if r['layer'] == name]
        if name == 'both':
            sel = [r for r in sel if r['run'] in e4]
        layer_rows.append(dict(layer=name, n=len(sel), source='E4 only' if name != 'guard only' else 'E3; obstacle/task confounded against E4',
                               **{k: float(np.nanmedian([float(r[k]) for r in sel])) for k in
                                  ('m2_frames', 'real_p5_cm', 'm5', 'm7', 'm10', '02_excess_p95_cm', '13_excess_p95_cm')}))
    write_csv(args.output / 'a6_layers_by_experiment.csv', layer_rows)

    # Preserve historical categories, but report descriptions rather than causes.
    episodes = load('a2/episodes.csv')
    label_map = {'input_loss': 'input_loss_associated', 'no_solution': 'relaxation_with_other_limit',
                 'reach_limited': 'workspace_clip_associated', 'avoidable_latency_speed': 'speed_or_acceleration_associated',
                 'avoidable_twin_error': 'clearance_disagreement', 'unexplained': 'unexplained'}
    counts = Counter()
    contacts = Counter()
    for row in episodes:
        row['historical_primary'] = row['primary']
        row['historical_primary_strict'] = row['primary_strict']
        row['primary_descriptive'] = label_map[row['primary_strict']]
        counts[row['primary_descriptive']] += 1
        contacts[row['primary_descriptive']] += int(float(row['contact_m2']) > 0)
        row['causal_status'] = 'association_only; physical_feasibility_not_established'
    write_csv(args.output / 'episodes_descriptive.csv', episodes)
    write_csv(args.output / 'episode_counts_descriptive.csv', [dict(category=k, episodes=counts[k], episodes_with_depth_proxy=contacts[k]) for k in sorted(counts)])

    replay = load('a4/paired_replay.csv')
    differences, clusters = [], []
    for key in ('rms_tanh50_mm', 'median_mm', 'p95_abs_mm'):
        dd, cc = pairs_summary(replay, key)
        differences.extend(dd)
        clusters.extend(cc)
    write_csv(args.output / 'warmup_paired_differences.csv', differences)
    write_csv(args.output / 'warmup_by_fit.csv', clusters)

    # Cache checks are secondary evidence: checksum every used cache, and retain
    # the fact that its upstream manifests were not independently reverified.
    margin_rows, correlation_rows, coverage_rows = [], [], []
    settings = {}
    for row in load('a2/run_summary.csv'):
        if float(row['v_act']) == .01 and float(row['d_face']) == .01:
            settings[row['run']] = row
    for rid, metadata in settings.items():
        day, name = rid.split('/')
        path = args.cache / f'2026-{day}_{name}' / 'frames.npz'
        update = args.cache / f'2026-{day}_{name}' / 'updates_0.010_0.010.npz'
        if not path.exists():
            continue
        inputs.add(path)
        with np.load(path, allow_pickle=False) as data:
            good = data['window'] & np.isfinite(data['real_clear']) & np.isfinite(data['twin_clear'])
            gap = data['twin_clear'][good] - data['real_clear'][good]
            margin_rows.append(dict(run=rid, experiment=metadata['experiment'], obstacle=metadata['obstacle'], cbf=metadata['cbf'],
                                    fit=metadata.get('fit', ''), frames=int(good.sum()), gap_max_m=float(gap.max()),
                                    gap_p95_m=float(np.quantile(gap, .95)), coverage_legacy_margin=float(np.mean(gap <= .11723287999866891))))
            cr = dict(run=rid, experiment=metadata['experiment'], obstacle=metadata['obstacle'], cbf=metadata['cbf'])
            for cam in (0, 1):
                pick = good & (data['camera'] == cam)
                cr[f'm3_cam{cam}'] = float(np.nanmedian(data['m3_median'][pick])) if pick.any() else math.nan
                cr[f'm4_cam{cam}'] = float(np.nanmedian((data['real_clear']-data['twin_clear'])[pick])) if pick.any() else math.nan
            correlation_rows.append(cr)
        if update.exists():
            inputs.add(update)
            with np.load(update, allow_pickle=False) as u:
                coverage_rows.append(dict(run=rid, experiment=metadata['experiment'],
                                          deadman_updates=int(u['window'].sum()), nonzero_command_updates=int(u['commanded'].sum()),
                                          legacy_seconds_at_15hz=float(u['commanded'].sum()/15),
                                          relaxation_sample_share=float(u['m6'][u['window']].mean()),
                                          relaxation_time_share=weighted_share(u['t'], u['m6'], u['window']),
                                          guard_sample_share=float(u['m7'][u['window']].mean())))
    write_csv(args.output / 'run_gap_scores.csv', margin_rows)
    write_csv(args.output / 'cross_camera_run_medians.csv', correlation_rows)
    write_csv(args.output / 'denominator_sensitivity.csv', coverage_rows)
    train = [r['gap_max_m'] for r in margin_rows if r['experiment'] == 'E3' and r['obstacle'] == 'box_1']
    q95 = conformal_order_stat(train, .05)
    q90 = conformal_order_stat(train, .10)
    margins = dict(calibration_runs=len(train), score='maximum gap over observed deadman depth frames per run',
                   finite_95pct_margin=bool(np.isfinite(q95)), margin95_m=float(q95) if np.isfinite(q95) else None,
                   margin90_m=q90, required_calibration_runs_for_any_finite_95pct_bound=19,
                   guarantee='none: run exchangeability, score selection and obstacle distribution shift are unestablished',
                   legacy_frame_quantile_m=.11723287999866891)
    for group in ('E3 box_2', 'E4', 'E5'):
        sel = [r for r in margin_rows if (r['experiment']+' '+r['obstacle'] if r['experiment']=='E3' else r['experiment']) == group]
        margins[group] = dict(runs=len(sel), runs_wholly_covered_by_legacy_margin=sum(r['gap_max_m'] <= .11723287999866891 for r in sel),
                             equal_run_mean_frame_coverage=float(np.mean([r['coverage_legacy_margin'] for r in sel])))
    correlations = {}
    for group, sel in [('all', correlation_rows), ('E3', [r for r in correlation_rows if r['experiment']=='E3']),
                       ('E3_on', [r for r in correlation_rows if r['experiment']=='E3' and r['cbf']=='True'])]:
        for a, b in [(0, 0), (1, 1), (0, 1), (1, 0)]:
            correlations[f'{group}: residual_camera{a}_gap_camera{b}'] = corr([r[f'm3_cam{a}'] for r in sel], [r[f'm4_cam{b}'] for r in sel])
    summary = dict(endpoint='depth-in-prism proxy, not confirmed physical contact',
                   e3_statistics=stat_rows, stale_a6_cells=len(disagreements),
                   episode_categories=dict(counts), episode_categories_are_causal=False,
                   warmup_replay_trajectories=len({r['run'] for r in differences}), distinct_distortion_fits=len({r['group'] for r in clusters}),
                   margin_checks=margins, cross_camera_correlations=correlations,
                   results_are='post-hoc reanalysis of one operator, one sheet and one session; no new hardware evidence')
    (args.output / 'audit_summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    code_inputs = sorted((source / 'experiments/hardware/analysis').glob('*.py'))
    inputs.update(code_inputs)
    inputs.add(Path(__file__).resolve())
    provenance = dict(input_sha256={str(p): digest(p) for p in sorted(inputs)},
                      oarbots_commit=subprocess.check_output(['git','-C',str(source),'rev-parse','HEAD'], text=True).strip(),
                      raw_manifests_independently_verified=False, cache_inputs_are_secondary=True,
                      analysis='2026-11-25 independent scientific audit', numpy=np.__version__)
    (args.output / 'provenance.json').write_text(json.dumps(provenance, indent=2)+'\n')
    print(json.dumps({k:summary[k] for k in ('stale_a6_cells','warmup_replay_trajectories','distinct_distortion_fits','margin_checks')}, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--oarbots', type=Path, default=Path('/home/taha/ros2_colcon_ws/src/oarbots'))
    parser.add_argument('--cache', type=Path, default=Path('/media/taha/ExtermeLinux/claude-1000/-home-taha-ros2-colcon-ws-src-oarbots/paper/cache'))
    parser.add_argument('--output', type=Path, required=True)
    run(parser.parse_args())


if __name__ == '__main__':
    main()
