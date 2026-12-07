#!/usr/bin/env python3
"""A11. Arm response from the recorded carries (paper_claude/v6). `fabric_run.sh paper a11 run`.

Commands: the final 15 Hz world command of every CBF update (after filter and safeguard), sent at twin time + delay, passed
through the bridge's workspace wall at the recorded grip position (the wall law of oarbot_simulation/oarbot/arm_response.py) and
its speed cap. Response: the measured robot grip velocity (TF, 30 Hz, central difference over 0.2 s). Model: dead time, then a
first-order lag towards delivery x command. Grid search over (dead, lag); delivery by least squares; per carry, both robots.
Output: arm.json (median and range over carries), arm.csv. Used by a12_closed (simulated robots) and by the paper's lag value.
"""
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'a11'
RATE = 60.


def wall(v, x, lo, hi, gain):
    """Bridge wall per axis (arrays (..., 3)): outward speed capped at gain x room, zero at or beyond the face."""
    up = np.where(x >= hi, 0., gain * np.maximum(hi - x, 0))
    dn = np.where(x <= lo, 0., gain * np.maximum(x - lo, 0))
    return np.clip(v, -dn, up)


def carry(run):
    c = hwdata.cbf(run)
    delay = hwdata.delay_sec(run)
    ct, cq = hwdata.corners(run)
    iv = hwdata.deadman_intervals(run)
    t0, t1 = iv[0][0], min(iv[-1][1], ct[-1])
    g = np.arange(t0 - 2, t1, 1 / RATE)
    (bx, gain, cap) = hwdata.boxes(run)
    k = np.clip(np.searchsorted(c['t'] + delay, g, side='right') - 1, 0, len(c['t']) - 1)
    ok = (g - (c['t'][k] + delay) >= 0) & (g - (c['t'][k] + delay) < .2) & c['enabled'][k] & hwdata.in_intervals(g, iv)
    cmd = np.where(ok[:, None, None], np.nan_to_num(c['final'][k]), 0.)
    pos = np.stack([np.stack([np.interp(g, ct, cq[:, r, a]) for a in range(3)], 1) for r in range(2)], 1)      # (G, 2, 3)
    for r, name in enumerate(('blue', 'silver')):
        lo, hi = (np.asarray(b, float) for b in bx[name])
        cmd[:, r] = wall(cmd[:, r], pos[:, r], lo, hi, gain)
        s = np.linalg.norm(cmd[:, r], axis=1, keepdims=True)
        cmd[:, r] *= np.minimum(1., cap / np.maximum(s, 1e-9))
    h = int(.1 * RATE)
    vel = np.full_like(pos, np.nan)
    vel[h:-h] = (pos[2 * h:] - pos[:-2 * h]) / (2 * h / RATE)
    use = hwdata.in_intervals(g, [(a + .5, b - .5) for a, b in iv]) & np.isfinite(vel).all((1, 2))
    return g, cmd, vel, use, pos


def respond(cmd, dead, lag):
    n = int(round(dead * RATE))
    x = np.concatenate((np.zeros((n, *cmd.shape[1:])), cmd))[:len(cmd)]
    if lag <= 0:
        return x
    a = 1 - np.exp(-1 / RATE / lag)
    y, s = np.zeros_like(x), np.zeros(x.shape[1:])
    for i in range(len(x)):
        s = s + a * (x[i] - s)
        y[i] = s
    return y


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    for run in catalog.closed_loop():
        g, cmd, vel, use, _ = carry(run)
        best = None
        for dead in np.arange(0, .46, .05):
            for lag in np.arange(0, .61, .05):
                y = respond(cmd, dead, lag)[use]
                v = vel[use]
                k = float((y * v).sum() / max((y * y).sum(), 1e-12))
                r2 = 1 - float(((v - k * y) ** 2).sum() / ((v - v.mean(0)) ** 2).sum())
                if best is None or r2 > best[0]:
                    best = (r2, dead, lag, k)
        rows.append(dict(run=run.id, label=run.label, r2=best[0], dead_s=best[1], lag_s=best[2], delivery=best[3]))
        print(rows[-1], flush=True)
    q = lambda k: [float(x) for x in np.percentile([r[k] for r in rows], [50, 5, 95])]                         # noqa: E731
    out = {k: dict(zip(('median', 'p5', 'p95'), q(k))) for k in ('r2', 'dead_s', 'lag_s', 'delivery')}
    out['dead_plus_lag_s'] = float(np.median([r['dead_s'] + r['lag_s'] for r in rows]))
    (OUT / 'arm.json').write_text(json.dumps(out, indent=1) + '\n')
    with open(OUT / 'arm.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    write_provenance(OUT, step='a11 run', params=dict(rate=RATE), runs=catalog.closed_loop())
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
