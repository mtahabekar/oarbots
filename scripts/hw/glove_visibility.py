#!/usr/bin/env python3
"""Per camera and per glove: how much of a run's motion (deadman on) the glove was detected, and its dropouts.

    python3 scripts/hw/glove_visibility.py experiments/hardware/sessions/<day>_fabric_run/<run> [...]

Reads <run>/auto_start.log (deadman intervals) and the per-camera perception logs from the large-file store
(/home/taha/fabric_hw_data/<day>_fabric_run_<run>/cameras/*_perception_logs.tar.gz, gloves.jsonl). Extracts to
/media/taha/ExtermeLinux/claude-1000/glove_visibility/<run>.
"""
import json
import sys
import tarfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from twin_audit import deadman_intervals  # noqa: E402

STORE = Path('/home/taha/fabric_hw_data')
WORK = Path('/media/taha/ExtermeLinux/claude-1000/glove_visibility')
HANDS = ('human_left', 'human_right')
GAP = .5


def glove_rows(run, camera):
    archive = STORE/f'{run.parent.name}_{run.name}'/'cameras'/f'{camera}_perception_logs.tar.gz'
    out = WORK/run.name/camera
    if not out.exists():
        out.mkdir(parents=True)
        with tarfile.open(archive) as tar:
            tar.extractall(out, filter='data')
    for path in sorted(out.rglob('gloves.jsonl')):
        for line in path.open():
            try:
                yield json.loads(line)
            except json.JSONDecodeError:
                continue


def report(run):
    intervals = [(a, b) for a, b in deadman_intervals(run) if np.isfinite(b)]
    print(f'== {run.name}: {len(intervals)} deadman interval(s), {sum(b-a for a, b in intervals):.0f} s of motion')
    if not intervals:
        return
    inside = lambda t: any(a <= t <= b for a, b in intervals)
    seen_any = {h: [] for h in HANDS}
    for camera in ('nuc', 'blue', 'silver'):
        rows = [r for r in glove_rows(run, camera) if inside(r['stamp'])]
        if not rows:
            print(f'  {camera:6s} no frames'); continue
        for hand in HANDS:
            ts = np.array([r['stamp'] for r in rows if any(h['hand'] == hand for h in r['hands'])])
            seen_any[hand].append(ts)
            support = [h['support'] for r in rows for h in r['hands'] if h['hand'] == hand]
            gaps = gap_list(ts, intervals)
            print(f'  {camera:6s} {hand:11s} {100*len(ts)/len(rows):3.0f}% of {len(rows)} frames, '
                  f'{len(gaps)} gaps > {GAP} s ({sum(gaps):.1f} s, longest {max(gaps, default=0):.1f} s)'
                  + (f', support median {np.median(support):.2f}' if support else ''))
    for hand in HANDS:
        gaps = gap_list(np.sort(np.concatenate(seen_any[hand])), intervals)
        print(f'  ANY    {hand:11s} {len(gaps)} gaps > {GAP} s ({sum(gaps):.1f} s, longest {max(gaps, default=0):.1f} s)')


def gap_list(ts, intervals):
    gaps = []
    for a, b in intervals:
        t = ts[(ts >= a) & (ts <= b)]
        d = np.diff(np.r_[a, t, b])
        gaps += [float(g) for g in d if g > GAP]
    return gaps


if __name__ == '__main__':
    for arg in sys.argv[1:]:
        report(Path(arg))
