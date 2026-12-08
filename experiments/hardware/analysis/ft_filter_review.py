#!/usr/bin/env python3
"""Review calibrated F/T recordings with offline filters and held-out comparisons.

Uses the verified world-frame calibrated caches from the December hardware review.
All filter settings are fixed across conditions. The first two runs supply model
gain/offset and timing diagnostics. Four subsequent runs are held out.
"""
import argparse
import csv
import gzip
import json
from pathlib import Path

import matplotlib
import numpy as np
from scipy.ndimage import median_filter, uniform_filter1d
from scipy.signal import butter, find_peaks, sosfiltfilt
from scipy.stats import pearsonr, spearmanr

matplotlib.use('Agg')
import matplotlib.pyplot as plt

REPO = Path(__file__).resolve().parents[3]
RUN_IDS = ('105115', '105548', '110215', '111109', '111441', '111807')
DEVELOPMENT = {'105115', '105548'}
RATE_HZ = 100
PRIMARY = 'median_lowpass_window'
METHODS = ('median', 'lowpass', 'median_lowpass', PRIMARY, 'adaptive_offset')
ROBOTS = ('blue', 'silver')


def sample_boolean(stamps, bag, name):
    index = np.searchsorted(bag[name + '_t'], stamps, side='right') - 1
    return (index >= 0) & (bag[name][index.clip(0)] > .5)


def moving(stamps, bag):
    return np.logical_and.reduce([
        sample_boolean(stamps, bag, name)
        for name in ('deadman', 'enable', 'arm_blue', 'arm_silver')
    ])


def resample(stamps, vectors, grid):
    return np.column_stack([
        np.interp(grid, stamps, vectors[:, axis]) for axis in range(3)
    ])


def slow_offset(vectors, initial, time_constant_s=10.):
    """Sensor-only robust EWMA trend. Sustained physical load also enters it."""
    alpha = 1. - np.exp(-1. / (RATE_HZ * time_constant_s))
    offset = np.array(initial, copy=True)
    history = np.empty_like(vectors)
    for index, vector in enumerate(vectors):
        innovation = np.clip(vector - offset, -2., 2.)
        offset += alpha * innovation
        history[index] = offset
    return vectors - history, history


def filters(vectors, initial):
    # Centered windows and zero-phase low-pass are for recorded-data analysis.
    median = median_filter(vectors, size=(51, 1), mode='nearest')
    sos = butter(4, 2., fs=RATE_HZ, output='sos')
    lowpass = sosfiltfilt(sos, vectors, axis=0)
    median_lowpass = sosfiltfilt(sos, median, axis=0)
    combined = uniform_filter1d(median_lowpass, size=25, axis=0, mode='nearest')
    relative, offset = slow_offset(combined, initial)
    return {
        'median': median,
        'lowpass': lowpass,
        'median_lowpass': median_lowpass,
        PRIMARY: combined,
        'adaptive_offset': relative,
    }, offset


def peak_agreement(model, measured):
    # Fixed prominence and time tolerance, identical for every run and method.
    first = find_peaks(model, prominence=.5, distance=50)[0]
    second = find_peaks(measured, prominence=.5, distance=50)[0]
    candidates = sorted(
        (abs(int(i) - int(j)), int(i), int(j))
        for i in first for j in second if abs(int(i) - int(j)) <= 75
    )
    used_first, used_second, ratios = set(), set(), []
    for _, i, j in candidates:
        if i in used_first or j in used_second:
            continue
        used_first.add(i)
        used_second.add(j)
        ratios.append(float(measured[j] / model[i]))
    denominator = len(first) + len(second)
    return dict(
        model_peaks=len(first), sensor_peaks=len(second), matched=len(ratios),
        f1=2 * len(ratios) / denominator if denominator else None,
        matched_amplitude_ratio_median=float(np.median(ratios)) if ratios else None,
    )


def metrics(model, measured):
    return dict(
        pearson=float(pearsonr(model, measured).statistic),
        spearman=float(spearmanr(model, measured).statistic),
        median_error_n=float(np.median(np.abs(model - measured))),
        rmse_n=float(np.sqrt(np.mean((model - measured) ** 2))),
        sensor_p95_n=float(np.percentile(measured, 95)),
        sensor_max_n=float(measured.max()),
        model_p95_n=float(np.percentile(model, 95)),
        peaks=peak_agreement(model, measured),
    )


def load_records():
    cache_root = REPO / 'experiments/hardware/results/postfit_six/calibrated_ft'
    records = []
    for rid in RUN_IDS:
        name = 'live_' + rid
        folder = REPO / 'experiments/hardware/sessions/2026-12-08_fabric_run' / name
        bag_path = REPO / 'experiments/hardware/results/run_checks' / name / 'cache'
        bag = dict(np.load(bag_path / ('2026-12-08_' + name) / 'bag.npz'))
        world = dict(np.load(cache_root / name / 'world_forces.npz'))
        with gzip.open(folder / 'twin.cbf.jsonl.gz', 'rt') as source:
            rows = [json.loads(line) for line in source]
        rows = [row for row in rows if row.get('grip_pull_n') is not None]
        stamps = np.array([row['twin_time'] for row in rows])
        pulls = np.array([row['grip_pull_n'] for row in rows])
        active = moving(stamps, bag)
        start, end = stamps[active][[0, -1]]
        condition = 'force' if rid in ('105115', '111109', '111441') else 'distance'
        for index, robot in enumerate(ROBOTS):
            measured_stamps = world[robot + '_t']
            lower = max(stamps[0], measured_stamps[0])
            upper = min(stamps[-1], measured_stamps[-1])
            grid = np.arange(lower, upper, 1. / RATE_HZ)
            measured = resample(measured_stamps, world[robot + '_world'], grid)
            model = resample(stamps, pulls[:, index], grid)
            pre = (grid >= start - 2.) & (grid < start)
            assert pre.sum() > RATE_HZ, 'Insufficient pre-arming baseline'
            sensor_filters, sensor_offset = filters(measured, np.median(measured[pre], axis=0))
            model_filters, model_offset = filters(model, np.median(model[pre], axis=0))
            window = (grid >= start) & (grid <= end) & moving(grid, bag)
            # Drop interpolation across any missing measured-force interval >0.1 s.
            right = np.searchsorted(measured_stamps, grid).clip(1, len(measured_stamps) - 1)
            window &= measured_stamps[right] - measured_stamps[right - 1] <= .1
            records.append(dict(
                run=name, robot=robot, condition=condition,
                split='development' if rid in DEVELOPMENT else 'held_out',
                grid=grid, start=start, window=window, pre=pre,
                sensor=sensor_filters, model=model_filters,
                sensor_offset=sensor_offset, model_offset=model_offset,
            ))
    return records


def frozen_magnitude_fits(records):
    fits = {}
    for robot in ROBOTS:
        selected = [r for r in records if r['robot'] == robot and r['split'] == 'development']
        model = np.concatenate([np.linalg.norm(r['model'][PRIMARY][r['window']], axis=1) for r in selected])
        measured = np.concatenate([np.linalg.norm(r['sensor'][PRIMARY][r['window']], axis=1) for r in selected])
        design = np.column_stack((model, np.ones(len(model))))
        gain, offset = np.linalg.lstsq(design, measured, rcond=None)[0]
        fits[robot] = dict(gain=float(gain), offset_n=float(offset))
    return fits


def sensitivity(records):
    """Report all cutoffs and window sizes, with circular-shift peak controls."""
    rng = np.random.default_rng(20261208)
    results = []
    for record in records:
        if record['split'] != 'held_out':
            continue
        window = record['window']
        for cutoff in (.5, 1., 2., 5.):
            sos = butter(4, cutoff, fs=RATE_HZ, output='sos')
            sensor = sosfiltfilt(sos, record['sensor']['median'], axis=0)
            model = sosfiltfilt(sos, record['model']['median'], axis=0)
            for window_s in (.25, .5, 1.):
                size = round(RATE_HZ * window_s)
                measured = np.linalg.norm(uniform_filter1d(sensor, size, axis=0)[window], axis=1)
                predicted = np.linalg.norm(uniform_filter1d(model, size, axis=0)[window], axis=1)
                result = dict(
                    run=record['run'], robot=record['robot'], cutoff_hz=cutoff,
                    window_s=window_s, **metrics(predicted, measured),
                )
                if window_s == .25:
                    shifts = rng.integers(500, len(measured) - 500, size=100)
                    null = [
                        peak_agreement(np.roll(predicted, int(shift)), measured)['f1']
                        for shift in shifts
                    ]
                    null = np.array([value for value in null if value is not None])
                    result['shifted_peak_f1_median'] = float(np.median(null))
                    result['shifted_peak_f1_p95'] = float(np.percentile(null, 95))
                results.append(result)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=REPO / 'experiments/hardware/results/postfit_six/filter_study')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    records = load_records()
    fits = frozen_magnitude_fits(records)
    results = []
    fig, axes = plt.subplots(6, 2, figsize=(12, 15))
    adaptive_fig, adaptive_axes = plt.subplots(6, 2, figsize=(12, 15))
    for record in records:
        window = record['window']
        run_rows = []
        for method in METHODS:
            measured = np.linalg.norm(record['sensor'][method][window], axis=1)
            model = np.linalg.norm(record['model'][method][window], axis=1)
            row = {name: record[name] for name in ('run', 'robot', 'condition', 'split')}
            row.update(method=method, **metrics(model, measured))
            results.append(row)
            run_rows.append(row)
        model = np.linalg.norm(record['model'][PRIMARY][window], axis=1)
        measured = np.linalg.norm(record['sensor'][PRIMARY][window], axis=1)
        fit = fits[record['robot']]
        predicted = fit['gain'] * model + fit['offset_n']
        row = {name: record[name] for name in ('run', 'robot', 'condition', 'split')}
        row.update(method='frozen_model_gain_offset', **metrics(predicted, measured))
        row['r2'] = float(1. - np.sum((predicted - measured) ** 2) / np.sum((measured - measured.mean()) ** 2))
        results.append(row)
        index = RUN_IDS.index(record['run'].removeprefix('live_'))
        ax = axes[index, ROBOTS.index(record['robot'])]
        x = record['grid'][window] - record['start']
        ax.plot(x, measured, color='#146b8b', lw=1.2, label='Filtered calibrated wrist')
        ax.plot(x, model, color='#b55c23', lw=1, label='Filtered twin')
        ax.plot(x, predicted, color='#55834b', lw=1, alpha=.8, label='Twin with frozen gain + offset')
        ax.set_title(f"{record['run']} · {record['robot']} · {record['split']}", fontsize=9)
        ax.set_ylabel('N')
        ax.grid(alpha=.2)
        if index == 0 and record['robot'] == 'blue':
            ax.legend(fontsize=7)
        adaptive_ax = adaptive_axes[index, ROBOTS.index(record['robot'])]
        adaptive_ax.plot(
            x, np.linalg.norm(record['sensor']['adaptive_offset'][window], axis=1),
            color='#146b8b', lw=1.2, label='Filtered wrist, slow offset removed',
        )
        adaptive_ax.plot(
            x, np.linalg.norm(record['model']['adaptive_offset'][window], axis=1),
            color='#b55c23', lw=1, label='Filtered twin, same processing',
        )
        adaptive_ax.set_title(f"{record['run']} · {record['robot']} · {record['split']}", fontsize=9)
        adaptive_ax.set_ylabel('Load-change magnitude (N)')
        adaptive_ax.grid(alpha=.2)
        if index == 0 and record['robot'] == 'blue':
            adaptive_ax.legend(fontsize=7)
        cache = {f'sensor_{key}': value for key, value in record['sensor'].items()}
        cache.update({f'model_{key}': value for key, value in record['model'].items()})
        np.savez(args.output / f"{record['run']}_{record['robot']}.npz",
                 time=record['grid'], motion_mask=window,
                 sensor_offset=record['sensor_offset'], model_offset=record['model_offset'], **cache)
    for ax in axes[-1]:
        ax.set_xlabel('Time since arming (s)')
    fig.suptitle('Offline filtering and frozen model correction', fontsize=13)
    fig.tight_layout()
    fig.savefig(args.output / 'filtered_comparison.png', dpi=140)
    for ax in adaptive_axes[-1]:
        ax.set_xlabel('Time since arming (s)')
    adaptive_fig.suptitle('Adaptive slow-offset removal — dynamic load component', fontsize=13)
    adaptive_fig.tight_layout()
    adaptive_fig.savefig(args.output / 'adaptive_comparison.png', dpi=140)
    summary = {}
    for method in METHODS + ('frozen_model_gain_offset',):
        held_out = [r for r in results if r['method'] == method and r['split'] == 'held_out']
        summary[method] = {
            key: float(np.median([r[key] for r in held_out]))
            for key in ('pearson', 'spearman', 'median_error_n', 'rmse_n')
        }
        f1 = [r['peaks']['f1'] for r in held_out if r['peaks']['f1'] is not None]
        summary[method]['peak_f1_median'] = float(np.median(f1)) if f1 else None
    report = dict(
        filter_settings=dict(rate_hz=RATE_HZ, median_window_s=.5, lowpass_hz=2., butterworth_order=4,
                             sliding_mean_s=.25, offset_time_constant_s=10., offset_innovation_clip_n=2.),
        interpretation=dict(
            absolute='Median, low-pass and sliding-window results retain recorded calibration.',
            adaptive='Hardware-only slow baseline tracker removes sustained physical load as well as drift. These results describe load changes.',
            timing='Centered windows and zero-phase low-pass use future recorded samples. They are offline results.',
            correction='Model gain/offset fitted on first force and baseline runs and frozen for the other four. Sensor calibration is unchanged.',
            peaks='Prominence 0.5 N, minimum separation 0.5 s, one-to-one matching tolerance 0.75 s.',
        ),
        development_runs=sorted(DEVELOPMENT), model_magnitude_fits=fits,
        held_out_medians=summary, runs=results, sensitivity=sensitivity(records),
    )
    (args.output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    with (args.output / 'metrics.csv').open('w', newline='') as stream:
        names = ['run', 'robot', 'condition', 'split', 'method', 'pearson', 'spearman', 'median_error_n', 'rmse_n', 'sensor_p95_n', 'sensor_max_n', 'model_p95_n']
        writer = csv.DictWriter(stream, fieldnames=names, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(results)
    print(json.dumps(dict(fits=fits, held_out_medians=summary), indent=2))


if __name__ == '__main__':
    main()
