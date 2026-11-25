"""Metrics M1-M23 (docs/fabric-analysis-procedure.md §6.1) with the analysis parameters of §6.2.

Two per-run tables, cached in WORK/cache/<run>/:
  frames(run)   one row per depth frame: M1 real clearance, M2 contact proxy, M3 twin - depth residual (frame median), M3c
                contact-region residual at each R_c, M19 corner residuals, M22 estimate contact-region residual, twin
                clearance and flags of the matched CBF update
  updates(run)  one row per CBF update: M5-M12, M17, twin clearance, robot grips, matched M1/M2, hand and robot speeds
Run-level summaries are computed by the analysis scripts from these tables.
"""
import json
from dataclasses import asdict, dataclass

import numpy as np
from scipy.ndimage import zoom
from scipy.spatial import cKDTree

import catalog
import hwdata

GATE_M = .15          # twin_audit.py: depth points within this of the twin surface are scored
FRAMES_VERSION = 3
UPDATES_VERSION = 6


@dataclass(frozen=True)
class Params:
    v_act: float = .01          # activity threshold (m/s)
    d_face: float = .01         # face proximity (m)
    w_med_sec: float = .23      # median filter width (7 samples at 30 Hz)
    rate: float = 30.           # resampling rate for speeds (Hz)
    v_jump: float = 1.5         # glove jump (m/s)
    v_move: float = .02         # moving (m/s)
    tau: float = .7             # latency window (s), first pass
    r_c: tuple = (.10, .15, .20)       # contact-region radii (m) for M3c, M22
    r_corner: tuple = (.10, .15, .20)  # material distance from a robot corner for M19 (m)
    merge_gap: float = .5       # episode merge gap (s)
    span_tol: float = .0005     # M12: within this of the twin's reach clamp

    def to_dict(self):
        return asdict(self)


P = Params()


# ------------------------------------------------------------------------------------------------ geometry helpers
def surface(grid_q):
    """Flattened points and upward unit normals of a (rows, cols, 3) surface grid (as twin_audit.py)."""
    normal = np.cross(np.gradient(grid_q, axis=1), np.gradient(grid_q, axis=0))
    normal /= np.maximum(np.linalg.norm(normal, axis=2, keepdims=True), 1e-12)
    flat, normals = grid_q.reshape(-1, 3), normal.reshape(-1, 3)
    if normals[:, 2].mean() < 0:
        normals = -normals
    return flat, normals


def signed(flat, normals, points):
    distance, index = cKDTree(flat).query(points)
    keep = distance < GATE_M
    return np.einsum('ij,ij->i', points[keep] - flat[index[keep]], normals[index[keep]]), index[keep], keep


def nearest(t_ref, t, max_dt):
    """Index into t_ref nearest to each t, and a mask where it is within max_dt."""
    t_ref = np.asarray(t_ref, float)
    i = np.clip(np.searchsorted(t_ref, t), 1, max(len(t_ref) - 1, 1))
    i = np.where(np.abs(t_ref[i - 1] - t) <= np.abs(t_ref[np.minimum(i, len(t_ref) - 1)] - t), i - 1, i)
    i = np.clip(i, 0, len(t_ref) - 1)
    return i, np.abs(t_ref[i] - t) <= max_dt


def interp_rows(t_ref, x, t):
    """Linear interpolation of x (N, ...) at times t."""
    flat = x.reshape(len(x), -1)
    out = np.stack([np.interp(t, t_ref, flat[:, j], left=np.nan, right=np.nan) for j in range(flat.shape[1])], -1)
    return out.reshape((len(t),) + x.shape[1:])


# ------------------------------------------------------------------------------------------------ per depth frame
def frames(run, p=P, refresh=False):
    cache = hwdata.cache_dir(run) / 'frames.npz'
    if cache.exists() and not refresh:
        d = dict(np.load(cache, allow_pickle=False))
        if int(d.get('version', 0)) == FRAMES_VERSION:
            return d
    tw = hwdata.twin(run)
    times = tw['times_ns'] / 1e9
    positions = tw['positions']
    uv = tw['uv'].astype(float)
    n = int(round(np.sqrt(len(uv))))
    grid = np.lexsort((uv[:, 0], uv[:, 1])).reshape(n, n)
    uv_flat = uv[grid.reshape(-1)]                           # material coords of the flattened grid
    side = hwdata.rest_lengths(run)['01']
    # material distance (m) of each grid particle from the robot corners: Blue uv (0, 0), Silver uv (1, 0)
    corner_uv = {'blue': np.array([0., 0.]), 'silver': np.array([1., 0.])}
    corner_dist = {k: np.linalg.norm(uv_flat - v, axis=1) * side for k, v in corner_uv.items()}
    dep = hwdata.depth(run)
    off, dt_ = dep['offsets'], dep['t']
    obs = hwdata.obstacle(run)
    capsule = obs.get('capsule') if obs else None
    prism = (obs or {}).get('prism') or {}
    footprint, top = np.array(prism.get('footprint', []), float), prism.get('top')
    c = hwdata.cbf(run)
    ci, cok = nearest(c['t'], dt_, .1)
    commanded = hwdata.commanded(run, c)
    window = hwdata.window_on(run, c)
    k_tw, ok_tw = nearest(times, dt_, .05)
    # estimator (rows with a measurement, at their measurement time)
    est = hwdata.data_file(run, 'estimate.npz', required=False)
    if est is not None:
        e = np.load(est)
        use = ~e['predicted']
        e_t, e_q = e['measurement_ns'][use] / 1e9, e['positions'][use]
        m = int(round(np.sqrt(e_q.shape[1])))
        k_e, ok_e = nearest(e_t, dt_, .05)
    J = len(dt_)
    out = {k: np.full(J, np.nan) for k in (
        'real_clear', 'inside_n', 'm3_median', 'm3_n', 'twin_clear', 'm3_abs_p95',
        *[f'm3c_{r:.2f}' for r in p.r_c], *[f'm3c_n_{r:.2f}' for r in p.r_c],
        *[f'e_m3c_{r:.2f}' for r in p.r_c], *[f'e_m3c_n_{r:.2f}' for r in p.r_c], 'e_m3_median',
        *[f'm19_{k}_{r:.2f}' for k in ('blue', 'silver') for r in p.r_corner],
        *[f'm19_rest_{k}_{r:.2f}' for k in ('blue', 'silver') for r in p.r_corner])}
    for j in range(J):
        pts = dep['points'][off[j]:off[j + 1]].astype(float)
        if capsule is not None and len(pts) >= 3:
            d = hwdata.capsule_distance(pts, capsule)
            if len(pts) >= 50:
                out['real_clear'][j] = np.sort(d)[2]
            if len(footprint) >= 3:
                out['inside_n'][j] = int((hwdata.inside_polygon(pts[:, :2], footprint) & (pts[:, 2] < top)).sum())
        else:
            d = None
        if cok[j]:
            out['twin_clear'][j] = c['clear'][ci[j]]
        if ok_tw[j] and len(pts):
            flat, normals = surface(positions[k_tw[j]].astype(float)[grid])
            r, index, keep = signed(flat, normals, pts)
            if len(r):
                out['m3_median'][j], out['m3_n'][j] = np.median(r), len(r)
                out['m3_abs_p95'][j] = np.percentile(np.abs(r), 95)
                if d is not None:
                    dk = d[keep]
                    for rc in p.r_c:
                        sel = dk < rc
                        out[f'm3c_n_{rc:.2f}'][j] = sel.sum()
                        if sel.sum() >= 3:
                            out[f'm3c_{rc:.2f}'][j] = np.median(r[sel])
                for k in ('blue', 'silver'):
                    cd = corner_dist[k][index]
                    for rr in p.r_corner:
                        near_c = cd < rr
                        if near_c.sum() >= 3:
                            out[f'm19_{k}_{rr:.2f}'][j] = np.median(r[near_c])
                        if (~near_c).sum() >= 3:
                            out[f'm19_rest_{k}_{rr:.2f}'][j] = np.median(r[~near_c])
        if est is not None and ok_e[j] and len(pts):
            q = e_q[k_e[j]].reshape(m, m, 3)
            fine = np.stack([zoom(q[..., a], (n - 1) / (m - 1) + 1e-9, order=1) for a in range(3)], -1)
            flat, normals = surface(fine)
            r, index, keep = signed(flat, normals, pts)
            if len(r):
                out['e_m3_median'][j] = np.median(r)
                if d is not None:
                    dk = d[keep]
                    for rc in p.r_c:
                        sel = dk < rc
                        out[f'e_m3c_n_{rc:.2f}'][j] = sel.sum()
                        if sel.sum() >= 3:
                            out[f'e_m3c_{rc:.2f}'][j] = np.median(r[sel])
    out.update(t=dt_, camera=dep['camera'].astype(int), n_points=dep['counts'].astype(int),
               cbf_index=np.where(cok, ci, -1), commanded=np.where(cok, commanded[ci], False),
               window=np.where(cok, window[ci], False), version=np.array(FRAMES_VERSION))
    np.savez(cache, **out)
    return out


# ------------------------------------------------------------------------------------------------ speeds
def corner_speeds(run, p=P):
    """Speeds of the four twin grips on a 30 Hz grid (twin time): t, speed (G, 4), velocity (G, 4, 3); median-filtered,
    glove jumps dropped (hand corners only)."""
    t, q = hwdata.corners(run)
    w = int(round(p.w_med_sec * p.rate)) | 1
    grid, qs = hwdata.resample(t, q, p.rate)
    for k in (2, 3):
        qs[:, k] = hwdata.drop_jumps(grid, qs[:, k], p.v_jump)
    qs = hwdata.median_filter(qs, w)
    vel = np.gradient(qs, 1 / p.rate, axis=0)
    speed = np.linalg.norm(vel, axis=2)
    speed[speed > p.v_jump] = np.nan
    # A missing grip freezes the twin's corner (speed 0, not the hand's speed): drop those samples for the hands.
    c = hwdata.cbf(run)
    i, ok = nearest(c['t'], grid, .1)
    frozen = ok & c['missing'][i]
    speed[frozen, 2:] = np.nan
    vel[frozen, 2:] = np.nan
    return grid, speed, vel


def follow_lag(grid, vel, max_lag=1.5, rate=30.):
    """M16: lag (s) maximising the cross-correlation of each hand's velocity with its side's robot velocity
    (right hand 2 -> Blue 0, left hand 3 -> Silver 1); returns [lag Blue side, lag Silver side]."""
    out = []
    for h, r in ((2, 0), (3, 1)):
        a, b = vel[:, h], vel[:, r]
        ok = np.isfinite(a).all(1) & np.isfinite(b).all(1)
        if ok.sum() < rate * 10:
            out.append(np.nan)
            continue
        a, b = np.where(ok[:, None], a, 0), np.where(ok[:, None], b, 0)
        best, best_lag = -np.inf, np.nan
        for L in range(0, int(max_lag * rate) + 1):
            cc = (a[:len(a) - L] * b[L:]).sum() / max(np.sqrt((a[:len(a) - L] ** 2).sum() * (b[L:] ** 2).sum()), 1e-12)
            if cc > best:
                best, best_lag = cc, L / rate
        out.append(best_lag)
    return out


# ------------------------------------------------------------------------------------------------ per CBF update
FACES = [f'{r}{a}{s}' for r in 'BS' for a in 'xyz' for s in '+-']


def updates(run, p=P, refresh=False):
    cache = hwdata.cache_dir(run) / f'updates_{p.v_act:.3f}_{p.d_face:.3f}.npz'
    if cache.exists() and not refresh:
        d = dict(np.load(cache, allow_pickle=False))
        if int(d.get('version', 0)) == UPDATES_VERSION:
            return d
    c = hwdata.cbf(run)
    t = c['t']
    n = len(t)
    delay = hwdata.delay_sec(run)
    d_cbf = c['cbf_out'] - c['nominal']               # (N, 2, 3)
    d_guard = c['final'] - c['cbf_out']
    m5 = np.nan_to_num(np.linalg.norm(d_cbf, axis=2)).max(1) > p.v_act
    m6 = (c['status'] > 0) & (np.nan_to_num(c['slack_soft']) > 0)
    # M7: the stretch guard's own change (its logged change_mps). Any change after the CBF (M7_post) also includes the
    # 0.15 m/s speed cap applied after it (2026-11-25: 40-60 % of post-CBF changes in guard-on runs, all in guard-off runs).
    m7_post = np.nan_to_num(np.linalg.norm(d_guard, axis=2)).max(1) > p.v_act
    m7 = np.nan_to_num(c['g_change']) > p.v_act
    _, _, cap = hwdata.boxes(run)
    m24 = np.nan_to_num(np.linalg.norm(c['cbf_out'], axis=2)).max(1) > cap + 1e-3    # the CBF asked for more than the cap
    m8 = c['g_status'] == 1
    m9 = m5 & m7 & (np.nan_to_num((d_cbf * d_guard).sum(axis=(1, 2))) < 0)
    # M10, M11: robot grip at the time the command reached the bridge (twin time t + delay = wall time of sending)
    ct, cq = hwdata.corners(run)
    grip = interp_rows(ct, cq[:, :2], t + delay)        # (N, 2, 3)
    (bx, gain, _) = hwdata.boxes(run)
    wall = np.zeros((n, len(FACES)), bool)
    wall_cbf = np.zeros((n, len(FACES)), bool)     # M10c: the wall clips a face the CBF's own correction pushes toward
    at_face = np.zeros((n, len(FACES)), bool)
    for ri, rname in enumerate(('blue', 'silver')):
        lo, hi = bx[rname]
        for ai in range(3):
            v = c['final'][:, ri, ai]
            x = grip[:, ri, ai]
            room_hi, room_lo = hi[ai] - x, x - lo[ai]
            fi_hi = FACES.index(f"{'BS'[ri]}{'xyz'[ai]}+")
            fi_lo = FACES.index(f"{'BS'[ri]}{'xyz'[ai]}-")
            with np.errstate(invalid='ignore'):
                wall[:, fi_hi] = (v > 0) & (v > gain * np.maximum(room_hi, 0) + p.v_act)
                wall[:, fi_lo] = (v < 0) & (-v > gain * np.maximum(room_lo, 0) + p.v_act)
                at_face[:, fi_hi] = room_hi < p.d_face
                at_face[:, fi_lo] = room_lo < p.d_face
            dc = np.nan_to_num(d_cbf[:, ri, ai])
            wall_cbf[:, fi_hi] = wall[:, fi_hi] & (dc > p.v_act / 2)
            wall_cbf[:, fi_lo] = wall[:, fi_lo] & (dc < -p.v_act / 2)
    # M12: twin spans at the reach clamp (robot-hand pairs)
    rest = hwdata.rest_lengths(run)
    twin_grips = interp_rows(ct, cq, t)
    m12 = np.zeros(n, bool)
    m12_pairs = np.zeros((n, len(hwdata.PAIRS)), bool)
    for pi, pr in enumerate(hwdata.PAIRS):
        i, j = hwdata.PAIR_CORNERS[pr]
        span = np.linalg.norm(twin_grips[:, i] - twin_grips[:, j], axis=1)
        with np.errstate(invalid='ignore'):
            m12_pairs[:, pi] = span >= rest[pr] * 1.002 - p.span_tol
    m12 = m12_pairs[:, 1:].any(1)       # robot-hand pairs (02, 13, 03, 12); 01 is robot-robot (never clamped)
    # speeds at update times
    g, speed, vel = corner_speeds(run, p)
    sp = interp_rows(g, speed, t)       # (N, 4)
    acc = np.linalg.norm(np.gradient(vel, 1 / p.rate, axis=0), axis=2)
    ac = interp_rows(g, hwdata.median_filter(acc, int(round(p.w_med_sec * p.rate)) | 1), t)
    # matched depth frame
    fr = frames(run, p)
    fi, fok = nearest(fr['t'], t, .1)
    real = np.where(fok, fr['real_clear'][fi], np.nan)
    inside = np.where(fok, fr['inside_n'][fi], np.nan)
    m3c = np.where(fok, fr['m3c_0.15'][fi], np.nan)
    out = dict(
        t=t, commanded=hwdata.commanded(run, c), window=hwdata.window_on(run, c), missing=c['missing'],
        m5=m5, m6=m6, m7=m7, m7_post=m7_post, m24=m24, m8=m8, m9=m9, m10=wall.any(1), m10_faces=wall, m10c=wall_cbf.any(1), m10c_faces=wall_cbf, m11=at_face.any(1), m11_faces=at_face,
        m12=m12, m12_pairs=m12_pairs, status=c['status'], slack_soft=c['slack_soft'], twin_clear=c['clear'],
        d_cbf=np.nan_to_num(np.linalg.norm(d_cbf, axis=2)), d_guard=np.nan_to_num(np.linalg.norm(d_guard, axis=2)),
        final_speed=np.nan_to_num(np.linalg.norm(c['final'], axis=2)), grip=grip,
        hand_speed=sp[:, 2:], robot_speed=sp[:, :2], hand_acc=ac[:, 2:],
        pairs=c['pairs'], g_status=c['g_status'], g_min_slack=c['g_min_slack'],
        real_clear=real, inside_n=inside, m3c=m3c, version=np.array(UPDATES_VERSION))
    np.savez(cache, **out)
    return out


def run_summary(run, p=P):
    """Shares of commanded updates in each state (A2 step 2) and speed statistics."""
    u = updates(run, p)
    cm = u['commanded']
    nc = int(cm.sum())
    share = lambda m: float(m[cm].mean()) if nc else np.nan   # noqa: E731
    g, speed, vel = corner_speeds(run, p)
    on = hwdata.in_intervals(g + hwdata.delay_sec(run), hwdata.deadman_intervals(run))
    hs = speed[on][:, 2:].ravel()
    hs = hs[np.isfinite(hs)]
    rs = speed[on][:, :2].ravel()
    rs = rs[np.isfinite(rs)]
    lag = follow_lag(g[on], vel[on], rate=p.rate) if on.sum() > 300 else [np.nan, np.nan]
    faces = u['m10_faces'][cm].sum(0)
    top = sorted(((FACES[i], int(faces[i])) for i in np.flatnonzero(faces)), key=lambda x: -x[1])[:3]
    wo = u['window']
    return dict(
        run=run.id, label=run.label, updates=nc, seconds=round(nc / 15., 1),
        cbf_active=share(u['m5']), no_solution=share(u['m6']), guard_active=share(u['m7']),
        post_cbf_change=share(u['m7_post']), speed_capped=share(u['m24']),
        guard_limited=share(u['m8']), conflict=share(u['m9']), wall_clip=share(u['m10']), at_face=share(u['m11']),
        span_full=share(u['m12']), no_solution_limited=share(u['m6'] & (u['m7'] | u['m8'] | u['m10'])),
        grip_missing=float(u['missing'][wo].mean()) if wo.any() else np.nan,
        twin_virtual=None,
        hand_p50=float(np.median(hs)) if len(hs) else np.nan, hand_p95=float(np.percentile(hs, 95)) if len(hs) else np.nan,
        hand_above_cap=float((hs > .15).mean()) if len(hs) else np.nan,
        robot_p95=float(np.percentile(rs, 95)) if len(rs) else np.nan, lag_blue=lag[0], lag_silver=lag[1],
        top_faces=json.dumps(top))
