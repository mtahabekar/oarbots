"""Scoring of a closed-loop re-run against the plant's truth (R3-R7). Writes <run>/score_rerun.json.

Safety: the true sheet's signed distance to the true table box (every particle minus its radius; the plant's table,
oarbot_simulation config/fabric_layout.json or the run's --table-h* arguments): minimum, 5th percentile, time touching
or inside (<= 0), time and depth below the CBF margin. Load: the plant's true robot-grip pull (its own mechanics, as
true_tension.py). Arms: from arm.npz, the fraction of commanded motion the workspace walls removed and the measured
hand-to-robot follow lag. Twin: CBF and stretch-guard status shares, the twin's own minimum capsule clearance.
Window: from the start of leader motion to its end + 3 s (manifest motion_window_s).
"""
import json
import re
import sys
from collections import Counter
from pathlib import Path

import numpy as np

PARTICLE_RADIUS = 0.008
LAYOUT = Path('/media/taha/ExtermeLinux/oarbot_simulation/config/fabric_layout.json')


def table_half(manifest):
    """(half extents, centre xy) of the plant's table: the layout's, or the run's --table-h*/--table-c* arguments."""
    half, center = list(json.loads(LAYOUT.read_text())['table_half_extents']), [0., 0.]
    args = manifest.get('plant_args', '')
    for i, k in enumerate(('hx', 'hy', 'hz')):
        m = re.search(rf'--table-{k} (-?[0-9.]+)', args)
        if m:
            half[i] = float(m.group(1))
    for i, k in enumerate(('cx', 'cy')):
        m = re.search(rf'--table-{k} (-?[0-9.]+)', args)
        if m:
            center[i] = float(m.group(1))
    return np.array(half, float), np.array(center, float)


def table_distance(points, half, center=(0., 0.)):
    local = points - np.array([center[0], center[1], half[2]])
    d = np.abs(local) - half
    return np.linalg.norm(np.maximum(d, 0.), axis=-1) + np.minimum(d.max(axis=-1), 0.)


# The stretch guard's pairs (fabric_twin.stretch.StretchGuard): Blue-right hand and Silver-left hand (edges), the robot
# pair (edge), and the two diagonals; corner order blue, silver, right hand, left hand (the plant's truth corners).
GUARD_PAIRS = ((0, 2), (1, 3), (0, 1), (0, 3), (1, 2))


def fabric_metrics(times, corners, window, width=.84, height=.84, slack=.035):
    """The guard's own objective, on the true sheet (2026-11-25, user: the guard protects the fabric from tearing and
    from slipping out of the grip; it is not obstacle avoidance): the largest stretch of a guarded grip pair beyond its
    rest length (%), and the time any pair is beyond its rest length and beyond the guard's limit (rest - slack)."""
    import numpy as np
    lo, hi = window
    w = (times >= lo) & (times <= hi)
    c = np.asarray(corners, float)[w]
    tw = times[w]
    dt = np.diff(tw, append=tw[-1])
    diag = float(np.hypot(width, height))
    rest = {(0, 2): height, (1, 3): height, (0, 1): width, (0, 3): diag, (1, 2): diag}
    ratio = np.column_stack([np.linalg.norm(c[:, i] - c[:, j], axis=1) / rest[(i, j)] for i, j in GUARD_PAIRS])
    over_rest = (ratio > 1.).any(axis=1)
    limit = np.array([(rest[pr] - slack) / rest[pr] for pr in GUARD_PAIRS])
    over_limit = (ratio > limit).any(axis=1)
    return dict(stretch_max_pct=float(100 * (ratio.max() - 1)), stretched_s=float(dt[over_rest].sum()),
                over_guard_limit_s=float(dt[over_limit].sum()))


def follow_lag(t, hands_v, robots_v, max_lag=1.5):
    """Lag (s) maximising the correlation of hand and robot vertical+horizontal velocity (per robot, then mean)."""
    dt = np.median(np.diff(t))
    lags = np.arange(0, int(max_lag / dt))
    out = []
    for r in range(2):
        best, arg = -np.inf, np.nan
        for k in lags:
            a = hands_v[:len(t) - k, r].reshape(-1)
            b = robots_v[k:, r].reshape(-1)
            if np.std(a) < 1e-6 or np.std(b) < 1e-6:
                continue
            c = np.corrcoef(a, b)[0, 1]
            if c > best:
                best, arg = c, k * dt
        out.append(arg)
    return out


def score(run, margin=None, write=True):
    run = Path(run)
    manifest = json.loads((run / 'manifest.json').read_text())
    lo, hi = manifest.get('motion_window_s', [12., manifest.get('duration_s', 60.)])
    half, center = table_half(manifest)
    if margin is None:
        import yaml
        margin = float(yaml.safe_load((run / 'twin.yaml').read_text())['cbf']['margin_m'])
    with np.load(run / 'truth.npz') as z:
        times, positions, corners = z['times_ns'] / 1e9, z['positions'], z['corners']
    w = (times >= lo) & (times <= hi)
    d = np.array([table_distance(p.astype(float), half, center).min() for p in positions[w]]) - PARTICLE_RADIUS
    tw = times[w]
    dt = np.diff(tw, append=tw[-1])
    out = dict(name=run.name, **{k: manifest.get(k) for k in ('study', 'condition', 'repeat', 'leader_speed', 'arm',
                                                             'margin_m', 'workspace')},
               window_s=[lo, hi], table_half_m=half.tolist(), table_center_m=center.tolist(), margin_m_used=margin,
               true_min_m=float(d.min()), true_p5_m=float(np.percentile(d, 5)),
               contact_time_s=float(dt[d <= 0].sum()), contact=bool((d <= 0).any()),
               below_margin_s=float(dt[d < margin].sum()), below_margin_depth_ms=float(((margin - d).clip(0) * dt).sum()))
    # the live twin's clearance against the truth (2026-11-25): the twin's smallest distance to the box minus the true
    # one at the same time; at the true closest approach, positive = the twin thought the sheet was safer than it was
    if (run / 'twin.npz').exists():
        with np.load(run / 'twin.npz') as z:
            zt, zq = z['times_ns'] / 1e9, z['positions']
        sel = np.flatnonzero((zt >= lo) & (zt <= hi))
        if len(sel):
            ct = np.array([table_distance(zq[i].astype(float), half, center).min() for i in sel]) - PARTICLE_RADIUS
            k = np.clip(np.searchsorted(tw, zt[sel]), 0, len(tw) - 1)
            cr = d[k]
            err = ct - cr
            j = int(np.argmin(cr))
            out.update(twin_clear_err_median_m=float(np.median(err)), twin_clear_err_abs_p95_m=float(np.percentile(np.abs(err), 95)),
                       twin_clear_at_true_min_m=float(ct[j]), twin_overestimate_at_true_min_m=float(ct[j] - cr[j]),
                       twin_clear_min_m=float(ct.min()))
    out.update(fabric_metrics(times, corners, (lo, hi)))
    # robots: lowest grips and how far they followed the hands
    k0 = int(np.searchsorted(times, lo))
    start = np.linalg.norm(corners[k0, :2] - corners[k0, 2:], axis=1)
    follow = np.abs(np.linalg.norm(corners[w, :2] - corners[w, 2:], axis=2) - start)
    out.update(formation_error_p95_m=float(np.percentile(follow, 95)), robot_z_min_m=float(corners[w, :2, 2].min()),
               hand_z_min_m=float(corners[w, 2:, 2].min()))
    v = np.gradient(corners[w], tw, axis=0)
    out['hand_speed_p95_mps'] = float(np.percentile(np.linalg.norm(v[:, 2:], axis=2), 95))
    out['robot_speed_p95_mps'] = float(np.percentile(np.linalg.norm(v[:, :2], axis=2), 95))
    out['follow_lag_s'] = follow_lag(tw, v[:, 2:], v[:, :2])
    # true pull at the robot grips (the plant's mechanics: carbon with the run's hidden material, fine mesh)
    try:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'analysis'))
        from true_tension import tension_series
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        import common
        mat = common.MATERIALS[manifest.get('material', 'A')]
        st, be = common.CARBON['stretch'], common.CARBON['bend']
        tt, pull = tension_series(str(run / 'truth.npz'), 56, (st[0] * mat['stretch'], st[1] * mat['stretch'], st[2]),
                                  tuple(b * mat['bend'] for b in be), window=[lo, hi])
        m = (tt >= lo) & (tt <= hi)
        out['pull_robot_p95_n'] = float(np.percentile(pull[m, :2], 95))
        out['pull_robot_max_n'] = float(pull[m, :2].max())
        np.savez(run / 'true_tension.npz', times=tt, tension=pull)
    except Exception as error:   # noqa: BLE001
        out['pull_error'] = str(error)
    # arms: wall clipping and delivery
    if (run / 'arm.npz').exists():
        with np.load(run / 'arm.npz') as z:
            at, rec, walled, deliv = z['sim_time'], z['received'], z['walled'], z['delivered']
        m = (at >= lo) & (at <= hi)
        r = np.linalg.norm(rec[m], axis=2)
        lost = np.linalg.norm(rec[m] - walled[m], axis=2)
        out['wall_clipped_share'] = float((lost > 0.005).mean())
        out['wall_removed_fraction'] = float(lost.sum() / max(r.sum(), 1e-9))
        out['delivered_fraction'] = float(np.linalg.norm(deliv[m], axis=2).sum() / max(r.sum(), 1e-9))
    # twin: CBF and guard
    path = run / 'twin.cbf.jsonl'
    if path.exists():
        rows = [json.loads(x) for x in path.read_text().splitlines() if x.strip()]
        rows = [x for x in rows if lo <= x.get('twin_time', -1) <= hi]
        if rows:
            out['cbf_status'] = dict(Counter(x.get('status', '') for x in rows))
            out['guard_status'] = dict(Counter((x.get('stretch_guard') or {}).get('status', 'off') for x in rows))
            mins = [x.get('min_clearance', np.inf) for x in rows if x.get('min_clearance') is not None]
            out['twin_capsule_min_m'] = float(min(mins)) if mins else None
            out['relaxed_share'] = float(np.mean([str(x.get('status', '')).startswith('relaxed') for x in rows]))
            g = [x.get('stretch_guard') or {} for x in rows]
            # the guard's own action (as A2's M7): it changed the command by more than 1 cm/s
            out['guard_active_share'] = float(np.mean([(y.get('change_mps') or 0.) > .01 for y in g]))
            slack = [y['min_slack_m'] for y in g if y.get('min_slack_m') is not None]
            out['guard_min_slack_m'] = float(min(slack)) if slack else None
    if (run / 'twin_eval.json').exists():
        e = json.loads((run / 'twin_eval.json').read_text())
        out['twin_error_p95_m'] = (e.get('surface_error_m') or {}).get('p95')
    if write:
        (run / 'score_rerun.json').write_text(json.dumps(out, indent=1, default=float))
    return out


if __name__ == '__main__':
    for p in sys.argv[1:]:
        s = score(p)
        print(s['name'], f"true min {s['true_min_m'] * 100:.1f} cm, contact {s['contact_time_s']:.2f} s, "
              f"below margin {s['below_margin_s']:.2f} s, pull p95 {s.get('pull_robot_p95_n', float('nan')):.1f} N")
