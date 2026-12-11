"""Was a run done properly? PASS or FAIL with reasons (`fabric_run.sh run-check <run>`; run at the end of every go).

Checks, each from the run's own logs and recordings:
  - motion: at least 50 s with the deadman on (procedure G: ~1 min carry, cue at 60 s)
  - both arms moved: grip range > 3 cm each (live_145805: commands sent, grips moved 0 cm)
  - recordings and cameras: scripts/hw/run_inventory.py (all three cameras >= 95 % of the motion, files saved,
    bag topics including both calibrated wrist F/T streams, twin faults <= 10 %); a glove gap fails above 2 s
    (the twin holds the hand's last position for short gaps; procedure G5)
  - CBF force rows (FORCE=on): the twin's grip force above its limit for at most 2 % of the motion, and the learned
    tension margin below the smallest limit after the settle window (8 Dec: 120-148 N before the settle fix, 1.4 N
    after). The share of relaxed updates is reported, not judged: the rows act on the predicted force, so an active
    limit relaxes often while the force stays under it (live_151229: 21 % relaxed, 0.9 % of the time above).
  - CBF strain rows (STRAIN=on): the strain measure above its limit for at most 2 % of the motion, and the learned
    strain margin below the limit (8 Dec morning: margin 3.8-5.7 x the 2 % placeholder, rows infeasible)
  - an exclude note (note.txt) is reported as FAIL; a keep note (note.txt "keep: <why>", the user's decision for that run)
    turns every failure into a note: the run counts, the reasons stay visible
Writes run_check.txt into the run folder.
"""
import contextlib
import gzip
import io
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_inventory  # noqa: E402

MIN_MOTION_S = 50.
MIN_RANGE_M = .03
MAX_HAND_GAP_S = 2.
MAX_ABOVE_LIMIT = .02


def condition(run):
    path = run/'condition.txt'
    return dict(line.split('=', 1) for line in path.read_text().split('\n') if '=' in line) if path.exists() else {}


def check(run):
    fails, notes = [], []
    note = (run/'note.txt').read_text().strip() if (run/'note.txt').exists() else ''
    if note.startswith('exclude:'):
        fails.append(f'flagged {note}')
    cond = condition(run)
    intervals = [(a, b) for a, b in run_inventory.deadman_intervals(run) if np.isfinite(b)]
    motion = sum(b-a for a, b in intervals)
    if motion < MIN_MOTION_S:
        fails.append(f'motion {motion:.0f} s (protocol ~1 min; at least {MIN_MOTION_S:.0f} s)')
    # recordings, cameras, hands, faults (the inventory's own report)
    buffer = io.StringIO()
    with contextlib.redirect_stdout(buffer):
        issues = run_inventory.report(run, hashes=True) or []
    for issue in issues:
        if ' unseen ' in issue and float(issue.split()[-2]) <= MAX_HAND_GAP_S:
            notes.append(issue)
        elif issue != 'no motion':
            fails.append(issue)
    # arms moved
    big = run_inventory.STORE/f'{run.parent.name}_{run.name}'
    twin = big/'twin.npz'
    if twin.exists() and intervals:
        d = np.load(twin)
        t = d['corners_ns']/1e9
        inside = np.any([(t >= a) & (t <= b) for a, b in intervals], axis=0)
        for i, r in enumerate(('blue', 'silver')):
            p = d['corners'][inside, i]
            extent = float(np.max(p.max(axis=0)-p.min(axis=0))) if len(p) else 0.
            if extent < MIN_RANGE_M:
                fails.append(f'{r} arm did not move ({100*extent:.1f} cm; Fabric Follow on the tablet? Kinova latch?)')
    # CBF force rows
    cbf = run/'twin.cbf.jsonl.gz'
    if cond.get('FORCE') == 'on' and cbf.exists() and intervals:
        rows = [json.loads(line) for line in gzip.open(cbf, 'rt')]
        rows = [r for r in rows if r.get('commands_enabled') and any(a <= r.get('twin_time', -1) <= b for a, b in intervals)]
        if rows:
            hard = sum(r['status'] == 'relaxed_hard' and not r.get('fault') for r in rows)/len(rows)
            limits = np.array((rows[0].get('tension_limits') or [0, 0])[:2], float)
            settled = [r for r in rows if not r.get('settling')]
            if not any('settling' in r for r in rows):
                fails.append('no settle window in the log (run before the 8 Dec settle fix)')
            margin = max((max(r['conformal']['tension']) for r in settled), default=0.)
            live = [r for r in settled if not r.get('fault')]
            force = np.array([r['tension'][:2] for r in live]) if live else np.zeros((0, 2))
            above = (force > limits[None, :]).any(axis=1).mean() if len(force) else 0.
            line = (f'twin grip force above {limits.tolist()} N for {100*above:.1f} % of the motion '
                    f'(max {force.max(axis=0).round(1).tolist() if len(force) else "-"} N); '
                    f'relaxed {100*hard:.0f} % of updates; tension margin max {margin:.2f} N')
            if above > MAX_ABOVE_LIMIT:
                fails.append(line + f' (above the limit > {100*MAX_ABOVE_LIMIT:.0f} %)')
            elif margin >= limits[limits > 0].min():
                fails.append(line + ' (margin at or above a limit: rows infeasible)')
            else:
                notes.append(line)
    # CBF strain rows (STRAIN=on): strain_ks is the KS soft maximum of measure/limit, so above 1 = above the limit
    if cond.get('STRAIN') == 'on' and cbf.exists() and intervals:
        rows = [json.loads(line) for line in gzip.open(cbf, 'rt')]
        rows = [r for r in rows if r.get('commands_enabled') and not r.get('settling') and not r.get('fault')
                and any(a <= r.get('twin_time', -1) <= b for a, b in intervals)]
        corners = rows[0].get('strain_corners', [0, 1, 2, 3]) if rows else []
        if rows:
            ks = np.array([[r['strain_ks'][c] for c in corners] for r in rows])
            above = (ks > 1).any(axis=1).mean()
            margin = max(max(r['conformal']['strain']) for r in rows)
            line = (f'strain (KS/limit) at corners {corners} above the limit for {100*above:.1f} % of the motion '
                    f'(p95 {np.percentile(ks, 95):.2f}); strain margin max {margin:.2f} of the limit')
            if above > MAX_ABOVE_LIMIT:
                fails.append(line + f' (above the limit > {100*MAX_ABOVE_LIMIT:.0f} %)')
            elif margin >= 1:
                fails.append(line + ' (margin at or above the limit: rows infeasible)')
            else:
                notes.append(line)
    if note.startswith('keep:'):
        notes = [f'kept ({note[5:].strip()}): {f}' for f in fails] + notes
        fails = []
    return cond, motion, fails, notes


def main():
    for arg in sys.argv[1:]:
        run = Path(arg).resolve()
        cond, motion, fails, notes = check(run)
        keys = ('TWIN', 'CBF', 'GUARD', 'FORCE', 'FORCE_LIMIT_N', 'STRAIN', 'NUDGE')
        lines = [f'== {run.name}: {"PASS" if not fails else "FAIL"}  ' + ' '.join(f'{k}={cond.get(k, "")}' for k in keys)
                 + f'  motion {motion:.0f} s']
        lines += [f'   FAIL  {f}' for f in fails] + [f'   note  {n}' for n in notes]
        print('\n'.join(lines))
        (run/'run_check.txt').write_text('\n'.join(lines)+'\n')


if __name__ == '__main__':
    main()
