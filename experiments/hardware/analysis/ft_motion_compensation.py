#!/usr/bin/env python3
"""Offline tool-inertia compensation from recorded pose and calibrated force.

Force-only adaptation of pose-aided Kalman load compensation. Tool COM position
already includes the rotational contribution to COM acceleration. Calibrated
force is F_contact - mass * acceleration_COM, so contact force adds mass*a_COM.
The existing gravity/gain/bias calibration is retained. Torque is not processed.

References
Farsoni et al., IEEE RA-L 2017, doi:10.1109/LRA.2017.2651393.
Nadeau et al., Automated Continuous Force-Torque Sensor Bias Estimation, 2024.
"""
import argparse
import csv
import gzip
import hashlib
import json
from pathlib import Path

import matplotlib
import numpy as np
import yaml
from scipy.signal import butter, sosfiltfilt

matplotlib.use('Agg')
import matplotlib.pyplot as plt

from ft_filter_review import (
    DEVELOPMENT, PRIMARY, REPO, ROBOTS, RUN_IDS, filters, metrics, moving, resample,
)

ROOT = REPO / 'experiments/hardware/results/postfit_six'
POSE_SIGMA_FLOOR_M = .0001
JERK_SIGMAS = (.1, .3, 1., 3., 10.)
FORCE_RATE_HZ = 100
LOWPASS_HZ = 2.5


def calibration(robot):
    path = REPO / 'src/oarbot_launch/config' / f'oarbot_{robot}_ft.yaml'
    return yaml.safe_load(path.read_text())['/**']['ros__parameters']


def extract_poses(output):
    """Read existing bag TF at joint-state stamps. No live ROS graph or motion."""
    from types import SimpleNamespace
    import rclpy.duration
    import rclpy.time
    from tf2_ros import Buffer, TransformException
    import hwdata

    for rid in RUN_IDS:
        run_name = 'live_' + rid
        destination = output / run_name / 'pose.npz'
        if destination.exists():
            continue
        destination.parent.mkdir(parents=True, exist_ok=True)
        folder = REPO / 'experiments/hardware/sessions/2026-12-08_fabric_run' / run_name
        run = SimpleNamespace(
            folder=folder, data=Path('/home/taha/fabric_hw_data') / f'{folder.parent.name}_{run_name}',
            day='2026-12-08', name=run_name, id=run_name,
        )
        buffer = Buffer(cache_time=rclpy.duration.Duration(seconds=3600))
        stamps = {robot: [] for robot in ROBOTS}
        topics = ['/tf', '/tf_static'] + [f'/oarbot_{robot}/joint_states' for robot in ROBOTS]
        for topic, message, _ in hwdata.bag_reader(run, topics):
            if topic == '/tf':
                for transform in message.transforms:
                    buffer.set_transform(transform, 'bag')
            elif topic == '/tf_static':
                for transform in message.transforms:
                    buffer.set_transform_static(transform, 'bag')
            else:
                robot = 'blue' if 'oarbot_blue' in topic else 'silver'
                stamps[robot].append(message.header.stamp)
        signals, coverage = {}, {}
        for robot in ROBOTS:
            center = np.array(calibration(robot)['center_of_mass_vector'])
            times, positions = [], []
            for stamp in stamps[robot]:
                try:
                    pose = buffer.lookup_transform(
                        'world', f'oarbot_{robot}/j2n6s300_ft_measurement',
                        rclpy.time.Time.from_msg(stamp),
                    ).transform
                except TransformException:
                    continue
                quaternion, translation = pose.rotation, pose.translation
                rotation = hwdata._quat_matrix(quaternion.x, quaternion.y, quaternion.z, quaternion.w)
                sensor_position = np.array([translation.x, translation.y, translation.z])
                positions.append(sensor_position + rotation @ center)
                times.append(stamp.sec + stamp.nanosec * 1e-9)
            times, unique = np.unique(times, return_index=True)
            signals[robot + '_t'] = times
            signals[robot + '_com'] = np.array(positions)[unique]
            coverage[robot] = dict(joint_samples=len(stamps[robot]), pose_samples=len(times))
        np.savez(destination, **signals)
        destination.with_suffix('.json').write_text(json.dumps(coverage, indent=2) + '\n')
        print(run_name, coverage, flush=True)


def transition(dt):
    return np.array([[1., dt, .5 * dt * dt], [0., 1., dt], [0., 0., 1.]])


def jerk_covariance(dt):
    return np.array([
        [dt**5 / 20., dt**4 / 8., dt**3 / 6.],
        [dt**4 / 8., dt**3 / 3., dt**2 / 2.],
        [dt**3 / 6., dt**2 / 2., dt],
    ])


def smooth_position(stamps, position, sigma_position, sigma_jerk, smooth=True):
    """Three-axis constant-acceleration KF with white jerk and an RTS backward pass."""
    count = len(stamps)
    states = np.zeros((count, 3, 3))  # sample, derivative, world axis
    states[0, 0] = position[0]
    covariances = np.empty((count, 3, 3))
    covariances[0] = np.diag([sigma_position**2, .01**2, 1.])
    prior_states = np.empty_like(states)
    prior_covariances = np.empty_like(covariances)
    prior_states[0], prior_covariances[0] = states[0], covariances[0]
    score = 0.
    for index, dt in enumerate(np.diff(stamps), start=1):
        motion = transition(dt)
        predicted_state = motion @ states[index - 1]
        predicted_covariance = motion @ covariances[index - 1] @ motion.T
        predicted_covariance += sigma_jerk**2 * jerk_covariance(dt)
        variance = predicted_covariance[0, 0] + sigma_position**2
        innovation = position[index] - predicted_state[0]
        gain = predicted_covariance[:, 0] / variance
        states[index] = predicted_state + gain[:, None] * innovation
        covariances[index] = predicted_covariance - np.outer(gain, predicted_covariance[0])
        prior_states[index] = predicted_state
        prior_covariances[index] = predicted_covariance
        score += 3. * np.log(variance) + innovation @ innovation / variance
    if smooth:
        for index in range(count - 2, -1, -1):
            motion = transition(stamps[index + 1] - stamps[index])
            gain = np.linalg.solve(prior_covariances[index + 1], motion @ covariances[index]).T
            states[index] += gain @ (states[index + 1] - prior_states[index + 1])
            covariances[index] += gain @ (covariances[index + 1] - prior_covariances[index + 1]) @ gain.T
    return states, covariances, float(score / count)


def load_run(rid, output):
    name = 'live_' + rid
    checks = REPO / 'experiments/hardware/results/run_checks' / name
    bag = dict(np.load(checks / 'cache' / ('2026-12-08_' + name) / 'bag.npz'))
    existing = json.loads((checks / 'force_review.json').read_text())
    pose = dict(np.load(output / name / 'pose.npz'))
    world = dict(np.load(ROOT / 'calibrated_ft' / name / 'world_forces.npz'))
    source = REPO / 'experiments/hardware/sessions/2026-12-08_fabric_run' / name / 'twin.cbf.jsonl.gz'
    with gzip.open(source, 'rt') as stream:
        debug = [json.loads(line) for line in stream]
    debug = [row for row in debug if row.get('grip_pull_n') is not None]
    return dict(
        rid=rid, name=name, bag=bag, pose=pose, world=world,
        start=existing['motion_window_epoch_s'][0], end=existing['motion_window_epoch_s'][1],
        twin_t=np.array([row['twin_time'] for row in debug]),
        twin=np.array([row['grip_pull_n'] for row in debug])[:, :2],
    )


def tune_motion(records):
    """Estimate position noise and select jerk process noise using pose innovations only."""
    settings = {}
    for robot in ROBOTS:
        development = [record for record in records if record['rid'] in DEVELOPMENT]
        noise = []
        for record in development:
            times = record['pose'][robot + '_t']
            position = record['pose'][robot + '_com']
            pre = (times >= record['start'] - 2.) & (times < record['start'])
            difference = np.diff(position[pre], n=2, axis=0)
            noise.extend(np.median(np.abs(difference - np.median(difference, axis=0)), axis=0) / (.67449 * np.sqrt(6.)))
        sigma = max(POSE_SIGMA_FLOOR_M, float(np.median(noise)))
        scores = []
        for jerk in JERK_SIGMAS:
            values = []
            for record in development:
                times = record['pose'][robot + '_t']
                position = record['pose'][robot + '_com']
                _, _, score = smooth_position(times - times[0], position, sigma, jerk, smooth=False)
                values.append(score)
            scores.append(dict(jerk_sigma=jerk, pose_score=float(np.mean(values))))
        selected = min(scores, key=lambda row: row['pose_score'])
        settings[robot] = dict(position_sigma_m=sigma, jerk_sigma=selected['jerk_sigma'], development_scores=scores)
    return settings


def lowpass(vectors):
    sos = butter(4, LOWPASS_HZ, fs=FORCE_RATE_HZ, output='sos')
    return sosfiltfilt(sos, vectors, axis=0)


def evaluate(records, settings, output):
    results = []
    figure, axes = plt.subplots(6, 2, figsize=(12, 15))
    for row_index, record in enumerate(records):
        saved = {}
        for robot_index, robot in enumerate(ROBOTS):
            times = record['pose'][robot + '_t']
            position = record['pose'][robot + '_com']
            cfg = settings[robot]
            state, covariance, _ = smooth_position(times - times[0], position, cfg['position_sigma_m'], cfg['jerk_sigma'])
            ft_times = record['world'][robot + '_t']
            lower = max(times[0], ft_times[0], record['twin_t'][0])
            upper = min(times[-1], ft_times[-1], record['twin_t'][-1])
            grid = lower + np.arange(0., upper - lower, 1. / FORCE_RATE_HZ)
            measured = resample(ft_times, record['world'][robot + '_world'], grid)
            acceleration = resample(times, state[:, 2], grid)
            mass = calibration(robot)['end_effector_mass']
            inertia_correction = mass * acceleration
            corrected = measured + inertia_correction
            original_filtered = lowpass(measured)
            corrected_filtered = lowpass(corrected)
            model = lowpass(resample(record['twin_t'], record['twin'][:, robot_index], grid))
            mask = moving(grid, record['bag']) & (grid >= record['start']) & (grid <= record['end'])
            # Reject kinematic interpolation across a genuine missing pose interval.
            right = np.searchsorted(times, grid).clip(1, len(times) - 1)
            mask &= times[right] - times[right - 1] <= .1
            pre = (grid >= record['start'] - 2.) & (grid < record['start'])
            reference_chain, _ = filters(measured, np.median(measured[pre], axis=0))
            corrected_chain, _ = filters(corrected, np.median(corrected[pre], axis=0))
            model_unfiltered = resample(record['twin_t'], record['twin'][:, robot_index], grid)
            model_chain, _ = filters(model_unfiltered, np.median(model_unfiltered[pre], axis=0))
            variants = [
                ('lowpass_reference', original_filtered, model),
                ('inertia_compensated', corrected_filtered, model),
                ('established_chain_reference', reference_chain[PRIMARY], model_chain[PRIMARY]),
                ('established_chain_compensated', corrected_chain[PRIMARY], model_chain[PRIMARY]),
            ]
            for method, vectors, model_vectors in variants:
                model_norm = np.linalg.norm(model_vectors[mask], axis=1)
                pre_model = np.median(model_vectors[pre], axis=0)
                model_change = np.linalg.norm(model_vectors[mask] - pre_model, axis=1)
                result = dict(
                    run=record['name'], robot=robot,
                    split='development' if record['rid'] in DEVELOPMENT else 'held_out',
                    method=method, **metrics(model_norm, np.linalg.norm(vectors[mask], axis=1)),
                )
                changed = np.linalg.norm(vectors[mask] - np.median(vectors[pre], axis=0), axis=1)
                result['baseline_change'] = metrics(model_change, changed)
                result['correction_p95_n'] = float(np.percentile(np.linalg.norm(inertia_correction[mask], axis=1), 95))
                result['pose_reconstruction_rmse_mm'] = float(np.sqrt(np.mean((state[:, 0] - position) ** 2)) * 1000.)
                result['acceleration_uncertainty_p95_mps2'] = float(np.percentile(np.sqrt(np.maximum(0., covariance[:, 2, 2])), 95))
                result['motion_samples'] = int(mask.sum())
                results.append(result)
            ax = axes[row_index, robot_index]
            elapsed = grid[mask] - record['start']
            ax.plot(elapsed, np.linalg.norm(original_filtered[mask], axis=1), color='#8a8a8a', lw=.8, alpha=.8, label='Calibrated wrist + low-pass')
            ax.plot(elapsed, np.linalg.norm(corrected_filtered[mask], axis=1), color='#146b8b', lw=1, label='Motion-compensated wrist')
            ax.plot(elapsed, np.linalg.norm(model[mask], axis=1), color='#b55c23', lw=1, label='Twin + same low-pass')
            ax.set_title(f"{record['name']} · {robot} · {results[-1]['split']}", fontsize=9)
            ax.set_ylabel('N')
            ax.grid(alpha=.2)
            if row_index == 0 and robot_index == 0:
                ax.legend(fontsize=7)
            saved.update({robot + '_time': grid, robot + '_mask': mask,
                          robot + '_original': measured, robot + '_corrected': corrected,
                          robot + '_acceleration': acceleration, robot + '_inertia_correction': inertia_correction,
                          robot + '_filtered_corrected': corrected_filtered, robot + '_filtered_reference': original_filtered,
                          robot + '_filtered_model': model,
                          robot + '_chain_reference': reference_chain[PRIMARY],
                          robot + '_chain_corrected': corrected_chain[PRIMARY],
                          robot + '_chain_model': model_chain[PRIMARY]})
        np.savez(output / record['name'] / 'motion_compensated.npz', **saved)
        print(record['name'], 'processed', flush=True)
    for ax in axes[-1]:
        ax.set_xlabel('Time since arming (s)')
    figure.suptitle('Independent tool-inertia compensation from recorded robot motion', fontsize=13)
    figure.tight_layout()
    figure.savefig(output / 'comparison.png', dpi=140)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--extract-poses', action='store_true', help='Requires the ROS environment; reads recorded bags')
    parser.add_argument('--output', type=Path, default=ROOT / 'motion_compensation')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if args.extract_poses:
        extract_poses(args.output)
        return
    records = [load_run(rid, args.output) for rid in RUN_IDS]
    settings = tune_motion(records)
    print('Frozen pose-only settings', json.dumps(settings), flush=True)
    results = evaluate(records, settings, args.output)
    summary = {}
    for method in ('lowpass_reference', 'inertia_compensated', 'established_chain_reference', 'established_chain_compensated'):
        selected = [row for row in results if row['method'] == method and row['split'] == 'held_out']
        summary[method] = {
            key: float(np.median([row[key] for row in selected]))
            for key in ('pearson', 'spearman', 'median_error_n', 'rmse_n', 'correction_p95_n')
        }
    report = dict(
        motion_settings=settings, lowpass_hz=LOWPASS_HZ, lowpass_order=4,
        development_runs=sorted(DEVELOPMENT), summary=summary, runs=results,
        methods=dict(
            acceleration='World COM position from recorded sensor TF and calibrated COM; white-jerk constant-acceleration KF plus RTS smoother.',
            compensation='F_contact_world = F_calibrated_world + calibrated_tool_mass * acceleration_COM_world.',
            calibration='Existing measured gain, gravity, mass, COM and force bias retained. Gravity is already removed from the calibrated topic.',
            bias='Additional bias fixed at zero. Loaded carries cannot independently anchor a freely adapting bias.',
            torque='Force component only. No tool inertia tensor is identified or assumed.',
            tuning='Pose innovations on first force/baseline pair only. F/T and twin forces never enter motion tuning.',
            matched_chain='Existing centered 0.5 s per-axis median, 2 Hz low-pass and 0.25 s sliding mean, evaluated with and without inertia compensation.',
            scope='Offline smoother and zero-phase low-pass. Results depend on the rigid-tool approximation and encoder-derived motion.',
            reference='Farsoni et al. 2017, doi:10.1109/LRA.2017.2651393; force-only COM-trajectory adaptation.',
        ),
        source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    )
    (args.output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    with (args.output / 'metrics.csv').open('w', newline='') as stream:
        fields = ['run', 'robot', 'split', 'method', 'pearson', 'spearman', 'median_error_n', 'rmse_n', 'sensor_p95_n', 'sensor_max_n', 'correction_p95_n']
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(results)
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
