#!/usr/bin/env python3
"""Summary of a `fabric_run.sh replay-check` output: did the live nodes do what the 2026-12-06 changes intend?

    python3 scripts/hw/replay_check.py <out_dir>

Checks (each PASS/FAIL with the number behind it):
  estimator  analyses published; share flagged degraded (was 100 % in November: the removed latency rule)
  twin       ran with the gated nudger; nudging used vertices (not all ignored); corners twin vs estimate on the
             analyses the nudger used (shared grip projection); dropout analyses degraded and skipped; frame time; faults
  pull       grip_pull_n logged in the CBF stream on every update, finite
"""
import json
import sys
from pathlib import Path

import numpy as np


def status_rows(path):
    rows = []
    for line in path.open():
        try:
            d = json.loads(line)
        except ValueError:
            continue
        values = d.get('values', d)
        if isinstance(values, dict) and 'frame' in values:
            rows.append(values)
    return rows


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return np.nan


def main():
    out = Path(sys.argv[1])
    checks = []
    est = np.load(out / 'estimate.npz')
    live = ~est['predicted']
    n = int(live.sum())
    degraded = float(est['degraded'][live].mean()) if n else np.nan
    checks.append(('estimator analyses', n > 50, f'{n}'))
    checks.append(('estimator degraded share < 50 %', degraded < .5, f'{100*degraded:.0f} %'))
    rows = status_rows(out / 'twin.status.jsonl')
    feed = [r for r in rows if 'used' in r]
    used = np.array([num(r.get('used')) for r in feed])
    checks.append(('twin status rows', len(rows) > 10, f'{len(rows)}'))
    checks.append(('nudging active (used vertices > 0 in > 50 % of status rows)', len(used) > 0 and np.mean(used > 0) > .5,
                   f'{len(used)} rows, used p50 {np.nanmedian(used) if len(used) else np.nan:.0f}'))
    # Corners: on the analyses the nudger used (not degraded). During a glove dropout the twin holds the hand where it
    # was and the estimator coasts it; those analyses are degraded and skipped by the gated nudger (reported apart).
    def corners(rows_):
        return np.array([json.loads(r['corner_mismatch_m']) for r in rows_ if r.get('corner_mismatch_m') is not None]).reshape(-1, 4)
    used_rows = [r for r in feed if r.get('skipped') != 'degraded estimate']
    skipped_rows = [r for r in feed if r.get('skipped') == 'degraded estimate']
    cu, cs = corners(used_rows), corners(skipped_rows)
    p95 = np.percentile(cu, 95, axis=0) if len(cu) else np.full(4, np.nan)
    checks.append(('corners twin vs estimate (analyses used): robots p95 < 2 mm, hands p95 < 2.5 cm',
                   len(cu) > 0 and p95[:2].max() < .002 and p95[2:].max() < .025,
                   f'p95 Blue/Silver/right/left {np.round(1e3*p95, 1).tolist()} mm over {len(cu)}; '
                   f'{len(cs)} degraded analyses skipped (hand dropouts: p95 {1e3*np.percentile(cs, 95) if len(cs) else 0:.0f} mm)'))
    faulted = [r for r in feed if r.get('fault')]
    checks.append(('a fault during an analysis made it degraded (nudger skipped it)',
                   len(faulted) == 0 or np.mean([r.get('skipped') == 'degraded estimate' for r in faulted]) > .9,
                   f'{sum(r.get("skipped") == "degraded estimate" for r in faulted)}/{len(faulted)}'))
    frame = np.array([num(r.get('frame_ms_p95')) for r in rows])
    checks.append(('twin frame p95 < 16.7 ms (median over status rows; GPU must be otherwise idle)', np.nanmedian(frame) < 16.7,
                   f'{np.nanmedian(frame):.1f} ms'))
    faults = sorted({r.get('fault') for r in rows if r.get('fault')})
    known = ('waiting', 'a grip measurement is missing')   # start-up; glove dropouts in the recorded input
    missing = np.mean([r.get('fault') == 'a grip measurement is missing' for r in rows]) if rows else 0.
    checks.append(('no faults other than start-up and glove dropouts', not [f for f in faults if not f.startswith(known)],
                   f'grip missing in {100*missing:.0f} % of status rows; others: '
                   + (', '.join(f for f in faults if not f.startswith(known)) or 'none')))
    pulls, total = [], 0
    for line in (out / 'twin.cbf.jsonl').open():
        try:
            d = json.loads(line)
        except ValueError:
            continue
        total += 1
        if d.get('grip_pull_n') is not None:
            pulls.append(np.asarray(d['grip_pull_n'], float))
    ok = len(pulls) > 0 and all(p.shape == (4, 3) and np.isfinite(p).all() for p in pulls)
    norms = np.linalg.norm(np.array(pulls), axis=2) if pulls else np.zeros((0, 4))
    checks.append(('grip_pull_n logged on every CBF update, finite', ok and len(pulls) == total,
                   f'{len(pulls)}/{total}; robot pull p50 {np.median(norms[:, :2]) if len(norms) else np.nan:.2f} N'))
    width = max(len(c[0]) for c in checks)
    for name, passed, detail in checks:
        print(f'{"PASS" if passed else "FAIL"}  {name.ljust(width)}  {detail}')
    (out / 'replay_check.json').write_text(json.dumps([dict(check=c, passed=bool(p), detail=d) for c, p, d in checks], indent=1))
    sys.exit(0 if all(p for _, p, _ in checks) else 1)


if __name__ == '__main__':
    main()
