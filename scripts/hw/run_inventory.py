#!/usr/bin/env python3
"""Completeness and quality of recorded live runs, for checking a block before analysis.

    ~/venvs/fabric_ros/bin/python scripts/hw/run_inventory.py experiments/hardware/sessions/<day>_fabric_run/live_* [--no-hash]

Per run: condition, motion (deadman on, auto_start.log), saved files, checksums (MANIFEST.sha256 and
large_files.sha256), and over the motion only:
  - each camera's live time (perception glove log frames; a camera is "lost" after a gap > 1 s),
  - the longest time neither glove camera saw a hand,
  - twin faults, twin and estimate record gaps, depth frames per camera in twin.depth.npz,
  - bag duration and message counts of the topics the analyses read.
"""
import argparse
import gzip
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).parent))
from glove_visibility import STORE, glove_rows, gap_list  # noqa: E402
from twin_audit import deadman_intervals  # noqa: E402

CAMERAS = ('nuc', 'blue', 'silver')
BAG_TOPICS = ('/oarbot_blue/fabric_cbf/cmd_world', '/oarbot_silver/fabric_cbf/cmd_world', '/fabric/twin/follower_cmd/blue',
              '/fabric/twin/follower_cmd/silver', '/tf', '/nuc/fabric/observations', '/oarbot_blue/azure_kinect/fabric/observations',
              '/oarbot_silver/azure_kinect/fabric/observations', '/fabric/estimated_state', '/fabric/twin/state',
              # recorded for evaluation only (user, 8 Dec: never used in a run)
              '/oarbot_blue/force_torque_calibrated', '/oarbot_silver/force_torque_calibrated')
SMALL = ('auto_start.log', 'condition.txt', 'compute.log', 'review.txt', 'audit.json', 'twin.cbf.jsonl.gz', 'twin.status.jsonl',
         'estimate.hands.npy', 'commit.txt', 'cell')
LARGE = ('bag', 'cameras', 'estimate.npz', 'twin.npz', 'twin.depth.npz', 'MANIFEST.sha256')


def covered(ts, intervals, gap=1.):
    """Seconds of the intervals with a sample within `gap` s (ts in s)."""
    total = 0.
    for a, b in intervals:
        t = np.sort(ts[(ts >= a-gap) & (ts <= b+gap)])
        if not len(t):
            continue
        edges = np.r_[max(a, t[0]), t.clip(a, b), min(b, t[-1])]
        d = np.diff(edges)
        total += float(d[d <= gap].sum())
    return total


def fused_cameras(run):
    """The cameras the run's live glove fusion used (its cell snapshot's fusion.yaml), as glove-log names."""
    path = run/'cell'/'fusion.yaml'
    if not path.exists():
        return list(CAMERAS)
    params = next(iter(yaml.safe_load(path.read_text()).values()))['ros__parameters']
    names = {'/nuc/': 'nuc', '/oarbot_blue/': 'blue', '/oarbot_silver/': 'silver'}
    return [name for prefix, name in names.items() if any(t.startswith(prefix) for t in params['observation_topics'])]


def check_hashes(root, manifest):
    bad = 0
    for line in manifest.read_text().splitlines():
        digest, name = line.split(maxsplit=1)
        path = root/name
        if not path.exists():
            bad += 1; continue
        h = hashlib.sha256()
        with path.open('rb') as f:
            for chunk in iter(lambda: f.read(1 << 22), b''):
                h.update(chunk)
        bad += h.hexdigest() != digest
    return bad


def report(run, hashes):
    big = STORE/f'{run.parent.name}_{run.name}'
    cond = dict(l.split('=', 1) for l in (run/'condition.txt').read_text().split() if '=' in l) if (run/'condition.txt').exists() else {}
    iv = [(a, b) for a, b in deadman_intervals(run) if np.isfinite(b)]
    motion = sum(b-a for a, b in iv)
    issues = []
    print(f'== {run.name}  NUDGE={cond.get("NUDGE", "?")}  motion {motion:.0f} s in {len(iv)} interval(s)')
    note = (run/'note.txt').read_text().strip() if (run/'note.txt').exists() else ''
    if note.startswith('exclude:'):
        print(f'   EXCLUDED ({note[8:].strip()})')
    # SAM=off (twin-only runs, 2026-12-09): no sheet observations, so no estimate and no sheet depth by design
    no_seg = 'Segmentation: none' in ((run/'segmentation.txt').read_text() if (run/'segmentation.txt').exists() else '')
    vision_only = {'estimate.hands.npy', 'estimate.npz', 'twin.depth.npz'}
    missing = ([f for f in SMALL if not (run/f).exists() and not (no_seg and f in vision_only)]
               + [f'large/{f}' for f in LARGE if not (big/f).exists() and not (no_seg and f in vision_only)])
    if no_seg:
        print('   segmentation none (SAM=off): estimate and sheet depth not expected')
    if missing:
        issues.append('missing ' + ', '.join(missing))
    if (run/'bag').exists():
        issues.append('bag still in the session folder (run not saved)')
    if not iv:
        issues.append('no motion')
        print('   ' + '; '.join(issues)); return issues
    if hashes:
        bad = (check_hashes(big, big/'MANIFEST.sha256') if (big/'MANIFEST.sha256').exists() else -1)
        print(f'   checksums: {"OK" if bad == 0 else f"{bad} BAD" if bad > 0 else "no manifest"}')
        if bad:
            issues.append('checksum mismatch')
    fused = fused_cameras(run)
    print(f'   live glove fusion and estimator cameras: {", ".join(fused)}')
    # cameras: live time from their glove logs
    for cam in CAMERAS:
        try:
            ts = np.array([r['stamp'] for r in glove_rows(run, cam)])
        except (FileNotFoundError, OSError) as error:
            print(f'   camera {cam:6s} no log ({error.__class__.__name__})'); issues.append(f'{cam} log missing'); continue
        live = covered(ts, iv)
        inside = np.sort(ts[np.any([(ts >= a) & (ts <= b) for a, b in iv], axis=0)]) if len(ts) else ts
        first_gap = None
        for a, b in iv:
            t = inside[(inside >= a) & (inside <= b)]
            d = np.diff(np.r_[a, t, b])
            k = np.where(d > 1.)[0]
            if len(k):
                first_gap = float(np.r_[a, t][k[0]] - iv[0][0]); break
        print(f'   camera {cam:6s} live {100*live/motion:3.0f} % of the motion'
              + (f' (first gap > 1 s at t+{first_gap:.0f} s)' if first_gap is not None else '')
              + ('' if cam in fused else ' [not fused live; in the bag]'))
        if live < .95*motion and cam in fused:
            issues.append(f'{cam} camera {100*live/motion:.0f} %')
    # hands seen by any camera
    seen = {h: [] for h in ('human_left', 'human_right')}
    for cam in fused:
        try:
            for r in glove_rows(run, cam):
                for h in r['hands']:
                    seen[h['hand']].append(r['stamp'])
        except (FileNotFoundError, OSError):
            pass
    for hand, ts in seen.items():
        gaps = gap_list(np.sort(np.array(ts)), iv)
        print(f'   {hand:11s} unseen by the fused cameras: {len(gaps)} gaps > 0.5 s, {sum(gaps):.1f} s, longest {max(gaps, default=0):.1f} s')
        if max(gaps, default=0) > 1.:
            issues.append(f'{hand} unseen {max(gaps):.1f} s')
    # twin faults in the motion
    cbf = run/'twin.cbf.jsonl.gz'
    if cbf.exists():
        rows = [json.loads(l) for l in gzip.open(cbf, 'rt')]
        t = np.array([r.get('twin_time', np.nan) for r in rows])
        inside = np.any([(t >= a) & (t <= b) for a, b in iv], axis=0)
        f = np.array([bool(r.get('fault')) for r in rows])[inside]
        c = np.array([r.get('min_clearance', np.nan) for r in rows])[inside]
        print(f'   twin in motion: faults {100*f.mean():.0f} %, capsule clearance min {100*np.nanmin(c):.1f} cm, '
              f'below 0 for {np.sum(c < 0)/max(len(c), 1)*motion:.1f} s')
        if f.mean() > .1:
            issues.append(f'twin faults {100*f.mean():.0f} %')
    # recordings
    for name, key in (('twin.npz', 'times_ns'), ('estimate.npz', 'times_ns')):
        path = big/name
        if path.exists():
            ts = np.load(path)[key]/1e9
            live = covered(ts, iv)
            print(f'   {name:14s} covers {100*live/motion:3.0f} % of the motion ({len(ts)} records)')
            if live < .95*motion:
                issues.append(f'{name} {100*live/motion:.0f} %')
    path = big/'twin.depth.npz'
    if path.exists():
        z = np.load(path)
        stamps, cams = z['stamps_ns']/1e9, z['camera']
        parts = []
        for cam in np.unique(cams):
            live = covered(stamps[cams == cam], iv)
            parts.append(f'{cam}: {100*live/motion:.0f} %')
        print(f'   twin.depth.npz frames per camera over the motion: {", ".join(parts)}')
    meta = big/'bag'/'metadata.yaml'
    if meta.exists():
        info = yaml.safe_load(meta.read_text())['rosbag2_bagfile_information']
        counts = {t['topic_metadata']['name']: t['message_count'] for t in info['topics_with_message_count']}
        dur = info['duration']['nanoseconds']/1e9
        empty = [t for t in BAG_TOPICS if counts.get(t, 0) == 0 and not (no_seg and t == '/fabric/estimated_state')]
        print(f'   bag {dur:.0f} s, {info["message_count"]} messages' + (f'; EMPTY: {", ".join(empty)}' if empty else ''))
        if empty:
            issues.append('empty bag topics ' + ', '.join(empty))
    print('   ISSUES: ' + ('; '.join(issues) if issues else 'none'))
    return issues


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('runs', nargs='+', type=Path)
    ap.add_argument('--no-hash', action='store_true', help='skip the checksums (they read every large file)')
    a = ap.parse_args()
    for run in a.runs:
        report(run, not a.no_hash)


if __name__ == '__main__':
    main()
