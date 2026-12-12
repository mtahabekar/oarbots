#!/usr/bin/env python3
"""Moment review of hardware session 2 (7-9 Dec 2026), following docs/fabric-moment-review-protocol.md.
`fabric_run.sh paper hw2 run|figure`.

All included recordings are read as one long recording whose settings switch between runs. Every CBF update (15 Hz,
twin time = physical time of the grip measurements) is labelled with what was configured and what was active at that
moment, and with the measured outcome at that moment. Incidents (episodes) are then built from the outcomes, and each
incident carries the labels of [start - TAU, end]: what the system saw, what it did, and what limited it.

  run     per-update table, episodes, time accounting -> results/paper/hw2_timeline/
  report  groups.csv (pooled by comparison group, group_of) and readings.csv (incident readings per group)
            updates.csv.gz      every CBF update of every included run (the aligned time table, protocol §8)
            episodes.csv        every incident with its concurrent labels and response
            condition_time.csv  per run, time per condition (one per update by the precedence below), outcome seconds
            config_time.csv     the same pooled by configuration, with incident rates per commanded minute
            runs.csv            per-run summary (configuration, motion, outcomes, timing)
            summary.json
  figure  the long timeline (commanded windows end to end) -> timeline_<k>.png

Run set: decisions of the user on 2026-12-11 (see RUNS / EXCLUDED). No deleted recording, no short or aborted run, no
FT=on or pre-settle-fix force run. The two sheet-B twin-only runs (live_105834, live_111152) are kept although their run
check failed (camera share, glove gap, twin force above the limit); the sheet-B tear (live_005409) and the force-row
run on the nominal B twin (live_100703) are kept as adverse incidents in their own configurations.

Axes per update (protocol §3; no workspace walls on 7-9 Dec, bridge.yaml workspace +-10 m):
  authority  deadman pressed (at t + delay), commands enabled, commanding (procedure §6.1)
  input      grip-missing fault (arms stop), each hand absent from /fabric/hand_states > HAND_AGE, each input camera
             silent > CAM_AGE, twin settling after a placement (2 s, from 8 Dec 14:3x), twin re-placed
  cbf        acting (|cbf - nominal| > v_act), status feasible / relaxed_soft (clearance rows slack) / relaxed_hard
             (force or strain rows slack), which row type was violated, asking above the 0.15 m/s cap
  guard      acting (its own change), limited, opposing the CBF
  twin       clearance to the capsule, grip force at each robot (CBF `tension`), strain at the robot grips
             (`strain_ks` x the run's weft limit), twin - depth residual (M3)
  measured   real clearance (third-closest depth point to the capsule, M1), depth inside the prism (M2), wrist load
             at each robot (calibrated F/T rotated to the world frame by the bag TF, trailing 0.5 s per-axis median as the node's measured_pull_change, minus
             its median over the 0.7 s after the deadman press, then magnitude; the absolute force is kept too),
             raw span excess per grip pair (TF robots, bag hands), hand speed

Incidents (inside the deadman-on window; merged across gaps < MERGE_S):
  clearance_lost     real clearance < margin (9.5 cm); `contact` if depth inside the prism (>= 3 points)
  load_over_limit    measured wrist force at a robot > the session limit (Blue 3.5 N, Silver 7.0 N = half the
                     7 Dec slip force) for >= LOAD_MIN_S; `over_slip` if above the 7 Dec slip force (6.9 / 13.9 N)
  twin_force_over    twin grip force at a robot > the same limit (what the model believed)
  span_over          raw span > rest + 3 cm on any pair for >= 0.5 s (M25, stretch-limit violation)
  input_loss         grip-missing fault, or a hand absent, for >= 0.5 s
Load basis (user 2026-12-11): change since the press, as the 7 Dec slip force was measured (change from a 2 s rest with
the sheet held); the absolute force carries a ~1.7-3.2 N cable push and the sheet weight. Sheet B is judged against
sheet A's limits (user 2026-12-11; B's slip force was never measured). The twin's force is the model's absolute grip
force, the quantity its rows limited.
"""
import argparse
import csv
import gzip
import json
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'hw2_timeline'
TAU = .7            # s, latency window before an incident (A8: follow lag + hand-state age)
MERGE_S = .5        # s, episode merge gap (procedure §6.2)
HAND_AGE = .3       # s
CAM_AGE = 1.        # s
MAX_DT = .2         # s, an update stands for at most this long
FT_WIN = .5         # s, trailing per-axis median of the wrist force (node.py measured_pull_change)
BASE_S = .7         # s after each deadman press: the rest value the load is measured from
LOAD_MIN_S = .2     # s, minimum duration of a measured-load incident
LIMIT = np.array([3.5, 7.0])     # N, Blue, Silver: session limits from 8 Dec 12:4x on (half the 7 Dec slip force)
SLIP = np.array([6.9, 13.9])     # N, 7 Dec slip force on sheet A (lab log 18:01-18:06); B never measured
SPAN_DELTA, SPAN_MIN_S = .03, .5
INPUT_MIN_S = .5
CAP = .15

D7, D8, D9 = '2026-12-07', '2026-12-08', '2026-12-09'
FIT_A7 = 'A: 7 Dec fit (warmup_1_1_202925, stretch 931)'
FIT_A8 = 'A: 8 Dec refit (warmup_1_1_103110, stretch 767, bend x5.1)'
FIT_AD = 'A: distorted x0.1/x10 then refit (warmup_1_1_195153)'
FIT_B = 'B: nominal material, grips-only median fit (warmup_1_1_002302)'

# (day, run, activity, fit/cell, note)
RUNS_SPEC = [
    (D7, 'warmup_1_1_182524', 'warm-up', 'A: before fit (stretch 1231)', 'E: first shape fit of sheet A'),
    (D7, 'pull_192518', 'pull staircase', 'A: 7 Dec 18:30 fit (warmup_1_1_182524)', 'F: staircase, person as the anchor'),
    (D7, 'warmup_1_1_202925', 'warm-up', 'A: 7 Dec 18:30 fit (warmup_1_1_182524)', 'E again after the wrist cameras'),
] + [(D7, f'live_{n}', 'carry', FIT_A7, 'G2 nudging') for n in
     ('213953', '220045', '220747', '222036', '222630', '223234', '223945', '224302', '224631')] + [
    (D8, 'live_101532', 'carry', FIT_A7, 'first force carry (development)'),
    (D8, 'warmup_1_1_103110', 'warm-up', FIT_A7, 'fresh warm-up and fit'),
] + [(D8, f'live_{n}', 'carry', FIT_A8, 'post-fit six') for n in ('105115', '105548', '110215', '111109', '111441', '111807')] + [
    (D8, f'live_{n}', 'carry', FIT_A8, 'force rows / distance baseline (claim 2)') for n in
    ('143041', '143443', '150209', '151229', '152955', '153358', '154549', '155158', '155534')] + [
    (D8, f'live_{n}', 'carry', FIT_A8, 'strain rows 7 % (claim 3)') for n in ('171523', '183235', '190133', '190921')] + [
    (D8, f'live_{n}', 'carry', FIT_A8, 'CBF off baseline (claim 1)') for n in ('191903', '192814', '193348')] + [
    (D8, 'warmup_1_1_195153', 'warm-up', 'A: distorted x0.1 stretch, x10 bend', 'warm-up fit from a distorted cell'),
    (D8, 'live_200456', 'carry', FIT_AD, 'force carry on the refitted distorted cell'),
    (D9, 'warmup_1_1_002302', 'warm-up', 'B: nominal carbon material', 'sheet B shape warm-up (SAM)'),
    (D9, 'live_005409', 'carry', FIT_B, 'sheet B distance baseline: sheet tore (adverse, kept)'),
    (D9, 'warmup_1_1_094331', 'warm-up', FIT_B, 'sheet B warm-up; fit reverted'),
    (D9, 'live_100703', 'carry', FIT_B, 'sheet B force rows on the nominal twin: arms moved on their own (adverse, kept)'),
    (D9, 'live_105834', 'carry', FIT_B, 'sheet B twin only, distance guard (run check FAIL, kept)'),
    (D9, 'live_111152', 'carry', FIT_B, 'sheet B twin only, force rows (run check FAIL, kept)'),
]
EXCLUDED = {
    'deleted recording (user 2026-12-11: no deleted run)': [
        'live_221550', 'live_095755', 'live_101338', 'live_124335', 'live_131124', 'live_132051', 'live_134004',
        'live_134439', 'live_134650', 'live_135053', 'live_144449', 'live_144741', 'live_145805', 'live_150956',
        'live_153903', 'live_154229', 'live_154910', 'live_170450', 'live_184803', 'live_192509', 'warmup_1_1_102843'],
    'withdrawn FT=on design (user 2026-12-11: exclude entirely)': ['live_125135'],
    'not saved / launch stopped before any press': ['live_223019', 'live_223801', 'live_110808', 'live_142358',
                                                    'live_182245', 'live_185344', 'live_103116', 'live_104704',
                                                    'warmup_1_1_000807', 'warmup_1_1_001050', 'warmup_1_1_001511',
                                                    'warmup_1_1_090848', 'warmup_1_1_091424'],
    'short or aborted (user 2026-12-11: exclude short runs)': [
        'live_215512', 'live_095603', 'live_103651', 'live_104729', 'pull_191225', 'pull_191451', 'pull_192033',
        'pull_192238', 'warmup_1_1_181736', 'warmup_10_0.1_194334'],
}
CONDITIONS = ('deadman_released', 'commands_disabled', 'input_degraded', 'settling', 'relaxed_hard', 'relaxed_soft',
              'guard_limited', 'guard_acting', 'cbf_acting', 'nominal')
EPISODE_KINDS = ('clearance_lost', 'load_over_limit', 'twin_force_over', 'span_over', 'input_loss')


def runs():
    return [catalog.Run(day, name, 'hw2') for day, name, *_ in RUNS_SPEC]


SPEC = {f'{d[5:]}/{n}': dict(activity=a, fit=f, note=o) for d, n, a, f, o in RUNS_SPEC}


# ------------------------------------------------------------------------------------------------ configuration
def condition(run):
    out = {}
    p = run.folder / 'condition.txt'
    for line in p.read_text().splitlines() if p.exists() else []:
        if '=' in line:
            k, v = line.split('=', 1)
            out[k.strip()] = v.strip()
    return out


def cbf_settings(run):
    """The run's CBF settings file (force runs: cell/cbf_force.json), else the package default (clearance rows)."""
    path = (hwdata.twin_cfg(run).get('cbf') or {}).get('config') or ''
    local = run.folder / 'cell' / Path(path).name if path else None
    if local is not None and local.exists():
        return json.loads(local.read_text())
    default = catalog.REPO / 'src/fabric_twin/config/cbf.json'
    return json.loads(default.read_text()) if default.exists() else {}


def config(run):
    c, s, spec = condition(run), cbf_settings(run), SPEC[run.id]
    sheet = c.get('SHEET') or ('B' if run.day == D9 else 'A')
    seg = (run.folder / 'segmentation.txt').read_text() if (run.folder / 'segmentation.txt').exists() else ''
    shape = 'none (twin only)' if 'none' in seg else 'SAM' if 'SAM' in seg else 'HSV'
    cbf_on = c.get('CBF', 'on') == 'on' and (hwdata.twin_cfg(run).get('cbf') or {}).get('controller', 'sensitivity') != 'none'
    guard_on = bool((hwdata.twin_cfg(run).get('stretch_guard') or {}).get('enabled'))
    force_on = c.get('FORCE') == 'on'
    limits = s.get('robot_tension_limits') if force_on else None
    strain_on = force_on and bool(s.get('strain_enabled'))
    weft = float(s.get('weft_strain_limit', .02))
    obstacle = bool(hwdata.obstacle(run))
    if spec['activity'] != 'carry':
        control = spec['activity']
    elif not cbf_on:
        control = 'guard only (CBF off)'
    elif force_on:
        control = f"CBF + force rows {limits[0]:g}/{limits[1]:g} N" + (f" + strain {weft:.0%}" if strain_on else '')
    elif guard_on:
        control = 'CBF + distance guard'
    else:
        control = 'CBF only'
    nudge = c.get('NUDGE', 'gated')
    label = f"{sheet} | {control}"
    if spec['activity'] == 'carry':
        label += f" | nudge {nudge}" + ('' if shape == 'HSV' else f" | {shape}") + ('' if obstacle else ' | no obstacle')
        if 'distorted' in spec['fit']:
            label += ' | distorted+refit cell'
    return dict(sheet=sheet, activity=spec['activity'], control=control, cbf=cbf_on, guard=guard_on, force=force_on,
                force_limits=limits, strain=strain_on, weft_limit=weft, nudge=nudge, shape=shape, obstacle=obstacle,
                fit=spec['fit'], note=spec['note'], label=label)


def input_cameras(run):
    names = set()
    for name in ('fusion.yaml', 'estimator.yaml'):
        f = run.folder / 'cell' / name
        if not f.exists():
            continue
        txt = json.dumps(yaml.safe_load(f.read_text()))
        for cam, key in (('blue_wrist', 'blue'), ('overhead', 'nuc'), ('silver_wrist', 'silver')):
            if f'/oarbot_{key}/' in txt or f'/{key}/' in txt or f'/{cam}/' in txt:
                names.add(cam)
    return sorted(names)


# ------------------------------------------------------------------------------------------------ CBF log extras
def cbf_extra(run, n):
    """Fields hwdata.cbf does not keep: status string, settling, tension (4), strain_ks (4), violated row types."""
    p = hwdata.data_file(run, 'twin.cbf.jsonl.gz', required=False) or hwdata.data_file(run, 'twin.cbf.jsonl')
    rows = []
    with (gzip.open(p, 'rt') if p.suffix == '.gz' else open(p)) as f:
        for line in f:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if d.get('twin_time') is not None:
                rows.append(d)
    rows = rows[:n]

    def arr4(d, k):
        try:
            a = np.array(d.get(k), float).ravel()
            return a if a.shape == (4,) else np.full(4, np.nan)
        except (TypeError, ValueError):
            return np.full(4, np.nan)

    wr = [d.get('worst_row_residual') or {} for d in rows]
    return dict(
        status=np.array([str(d.get('status', '')) for d in rows]),
        settling=np.array([bool(d.get('settling')) for d in rows]),
        tension=np.stack([arr4(d, 'tension') for d in rows]) if rows else np.zeros((0, 4)),
        strain_ks=np.stack([arr4(d, 'strain_ks') for d in rows]) if rows else np.zeros((0, 4)),
        res_clear=np.array([max(float(w.get('clearance', 0) or 0), float(w.get('terminal', 0) or 0)) for w in wr]),
        res_tension=np.array([float(w.get('tension', 0) or 0) for w in wr]),
        res_strain=np.array([float(w.get('strain', 0) or 0) for w in wr]),
        fault=np.array([str(d.get('fault', '') or '') for d in rows]))


# ------------------------------------------------------------------------------------------------ measured signals
def hand_absent(b, t):
    out = np.ones((len(t), 2), bool)
    for i in range(2):
        ht = np.sort(b['hands_t'][np.isfinite(b['hands'][:, i, 0])])
        if len(ht):
            k = np.searchsorted(ht, t, side='right') - 1
            ok = k >= 0
            out[ok, i] = (t[ok] - ht[k[ok]]) > HAND_AGE
    return out


def camera_down(run, b, t):
    used = input_cameras(run)
    out = {}
    for cam, key in (('blue_wrist', 'blue'), ('overhead', 'nuc'), ('silver_wrist', 'silver')):
        down = np.zeros(len(t), bool)
        if cam in used:
            ts = np.sort(np.concatenate([b.get(f'obs_{key}_t', np.zeros(0)), b.get(f'gloves_{key}_t', np.zeros(0))]))
            down[:] = True
            if len(ts):
                k = np.searchsorted(ts, t, side='right') - 1
                ok = k >= 0
                down[ok] = (t[ok] - ts[k[ok]]) > CAM_AGE
        out[cam] = down
    return out, used


def ft_world(run):
    """Calibrated wrist force rotated into the world frame at each sample's stamp (bag /tf), cached per run:
    {robot}_t, {robot}_world (N, 3). The calibration's gravity and gain compensation are kept; the rotation makes a
    rest value subtracted later a world-fixed one (as the 8 Dec force review and the slip measurement, base frame)."""
    cache = hwdata.cache_dir(run) / 'ft_world.npz'
    if cache.exists() and cache.stat().st_mtime > hwdata.bag_path(run).stat().st_mtime:
        return dict(np.load(cache))
    import rclpy.duration
    import rclpy.time
    from tf2_ros import Buffer, TransformException
    buf = Buffer(cache_time=rclpy.duration.Duration(seconds=7200))
    samples = {'blue': [], 'silver': []}
    topics = ['/tf', '/tf_static', '/oarbot_blue/force_torque_calibrated', '/oarbot_silver/force_torque_calibrated']
    for topic, m, _ in hwdata.bag_reader(run, topics):
        if topic == '/tf':
            for tr in m.transforms:
                buf.set_transform(tr, 'bag')
        elif topic == '/tf_static':
            for tr in m.transforms:
                buf.set_transform_static(tr, 'bag')
        else:
            robot = 'blue' if 'blue' in topic else 'silver'
            f = m.wrench.force
            samples[robot].append((m.header.stamp, m.header.frame_id, (f.x, f.y, f.z)))
    out = {}
    for robot, rows in samples.items():
        ts, fw = [], []
        for stamp, frame, f in rows:
            try:
                q = buf.lookup_transform('world', frame, rclpy.time.Time.from_msg(stamp)).transform.rotation
            except TransformException:
                continue
            ts.append(stamp.sec + stamp.nanosec * 1e-9)
            fw.append(hwdata._quat_matrix(q.x, q.y, q.z, q.w) @ np.array(f))
        out[f'{robot}_t'] = np.array(ts, float)
        out[f'{robot}_world'] = np.array(fw, float).reshape(-1, 3)
    np.savez(cache, **out)
    return out


def wrist_force(b, t, dmi, fw=None):
    """(N, 2) wrist load at each robot and (N, 2) absolute force. Both use the calibrated force with a trailing FT_WIN
    per-axis median. Load = |filtered - rest|, rest = per-axis median over the BASE_S after the deadman press that
    opened the update's interval (arms still while the twin rebuilds; user 2026-12-11: change since the press, the
    basis of the 7 Dec slip force). NaN without samples."""
    load, absolute = np.full((len(t), 2), np.nan), np.full((len(t), 2), np.nan)
    for ri, robot in enumerate(('blue', 'silver')):
        ft, f = fw[f'{robot}_t'], fw[f'{robot}_world']
        if not len(ft):
            continue
        order = np.argsort(ft)
        ft, f = ft[order], f[order]
        lo = np.searchsorted(ft, t - FT_WIN)
        hi = np.searchsorted(ft, t, side='right')
        filt = np.full((len(t), 3), np.nan)
        for i in range(len(t)):
            if hi[i] - lo[i] >= 5:
                filt[i] = np.median(f[lo[i]:hi[i]], axis=0)
        absolute[:, ri] = np.linalg.norm(filt, axis=1)
        for a, e in dmi:
            sel = (ft > a) & (ft <= a + BASE_S)
            if sel.sum() < 10:
                continue
            rest = np.median(f[sel], axis=0)
            m = (t >= a - .15) & (t <= e)
            load[m, ri] = np.linalg.norm(filt[m] - rest, axis=1)
    return load, absolute


def raw_span_excess(run, b, t):
    """(N, 5) raw span - rest per pair (hwdata.PAIRS order) at update times; robots from twin.npz (raw TF), hands
    from the bag (jump-filtered, median-filtered), as a6_guard.raw_spans."""
    p = metrics.P
    ct, cq = hwdata.corners(run)
    w = int(round(p.w_med_sec * p.rate)) | 1
    if not len(b['hands_t']):
        return np.full((len(t), 5), np.nan)
    t0, t1 = max(ct[0], b['hands_t'][0]), min(ct[-1], b['hands_t'][-1])
    grid, robots = hwdata.resample(ct, cq[:, :2], p.rate, t0, t1)
    hands = np.full((len(grid), 2, 3), np.nan)
    for i in range(2):
        ok = np.isfinite(b['hands'][:, i, 0])
        if ok.sum() < 2:
            continue
        g2, h = hwdata.resample(b['hands_t'][ok], b['hands'][ok, i], p.rate, t0, t1)
        h = hwdata.drop_jumps(g2, h, p.v_jump)
        hands[:, i] = hwdata.median_filter(h, w)[:len(grid)]
    grips = np.concatenate([robots, hands[:, 1:2], hands[:, 0:1]], axis=1)
    rest = hwdata.rest_lengths(run)
    exc = np.stack([np.linalg.norm(grips[:, i] - grips[:, j], axis=1) - rest[pr]
                    for pr, (i, j) in hwdata.PAIR_CORNERS.items()], 1)
    over = np.nan_to_num(exc, nan=-1).max(1) > SPAN_DELTA
    keep = np.zeros_like(over)
    for a, b_ in hwdata.intervals_from_bool(grid, over):
        if b_ - a >= SPAN_MIN_S:
            keep[(grid >= a) & (grid < b_)] = True
    i, ok = metrics.nearest(grid, t, .1)
    out = np.where(ok[:, None], exc[i], np.nan)
    return out, ok & keep[i]


def replacements(run, t):
    s = hwdata.status_log(run, keys=('replaced', 'spawns'))
    ev = np.zeros(len(t), bool)
    if len(s['t']) > 1:
        inc = np.flatnonzero(np.diff(np.nan_to_num(s['replaced'])) > 0) + 1
        for k in inc:
            i, ok = metrics.nearest(t + hwdata.delay_sec(run), np.array([s['t'][k]]), 1.)
            if ok[0]:
                ev[i[0]] = True
    return ev


# ------------------------------------------------------------------------------------------------ per update
def table(run):
    cfg = config(run)
    c = hwdata.cbf(run)
    t = c['t']
    n = len(t)
    x = cbf_extra(run, n)
    delay = hwdata.delay_sec(run)
    b = hwdata.bag(run)
    dmi = hwdata.deadman_intervals(run)
    dm = hwdata.in_intervals(t + delay, dmi)
    enabled = c['enabled'].astype(bool)
    nonzero = np.nan_to_num(np.linalg.norm(c['final'], axis=2)).max(1) > 0
    d_cbf = np.nan_to_num(np.linalg.norm(c['cbf_out'] - c['nominal'], axis=2)).max(1)
    d_guard_vec = c['final'] - c['cbf_out']
    m5 = cfg['cbf'] & (d_cbf > metrics.P.v_act)
    m7 = np.nan_to_num(c['g_change']) > metrics.P.v_act
    m9 = m5 & m7 & (np.nan_to_num(((c['cbf_out'] - c['nominal']) * d_guard_vec).sum(axis=(1, 2))) < 0)
    st = x['status']
    ha = hand_absent(b, t)
    cam, used = camera_down(run, b, t)
    fm, fabs = wrist_force(b, t, dmi, ft_world(run))
    try:
        span, span_over = raw_span_excess(run, b, t)
    except Exception:  # noqa: BLE001 (no twin.npz corners)
        span, span_over = np.full((n, 5), np.nan), np.zeros(n, bool)
    margin = hwdata.margin(run)
    real = inside = m3 = np.full(n, np.nan)
    if cfg['obstacle'] or hwdata.data_file(run, 'twin.depth.npz', required=False) is not None:
        if hwdata.data_file(run, 'twin.depth.npz', required=False) is not None:
            fr = metrics.frames(run)
            fi, fok = metrics.nearest(fr['t'], t, .1)
            real = np.where(fok, fr['real_clear'][fi], np.nan)
            inside = np.where(fok, fr['inside_n'][fi], np.nan)
            m3 = np.where(fok, fr['m3_median'][fi], np.nan)
    try:
        g, speed, _ = metrics.corner_speeds(run)
        sp = metrics.interp_rows(g, speed, t)
    except Exception:  # noqa: BLE001
        sp = np.full((n, 4), np.nan)
    rows = dict(
        run=np.full(n, run.id), t=t, deadman=dm, enabled=enabled,
        commanding=enabled & dm & ~c['missing'] & nonzero, window=enabled & dm,
        grip_missing=c['missing'], hand_left_absent=ha[:, 0], hand_right_absent=ha[:, 1],
        cam_blue_down=cam['blue_wrist'], cam_overhead_down=cam['overhead'], cam_silver_down=cam['silver_wrist'],
        settling=x['settling'], replaced=replacements(run, t),
        cbf_acting=m5, cbf_change=d_cbf, status=st,
        relaxed_soft=(st == 'relaxed_soft'), relaxed_hard=(st == 'relaxed_hard'),
        row_clear_violated=x['res_clear'] > 0, row_tension_violated=x['res_tension'] > 0,
        row_strain_violated=x['res_strain'] > 0, slack_soft=c['slack_soft'], slack_hard=c['slack_hard'],
        above_cap=np.nan_to_num(np.linalg.norm(c['cbf_out'], axis=2)).max(1) > CAP + 1e-3,
        guard_on=c['guard_on'], guard_acting=m7, guard_limited=c['g_status'] == 1, guard_opposing=m9,
        guard_min_slack=c['g_min_slack'],
        twin_clear=c['clear'], twin_force_blue=x['tension'][:, 0], twin_force_silver=x['tension'][:, 1],
        twin_force_hand_right=x['tension'][:, 2], twin_force_hand_left=x['tension'][:, 3],
        twin_strain_blue=x['strain_ks'][:, 0] * cfg['weft_limit'], twin_strain_silver=x['strain_ks'][:, 1] * cfg['weft_limit'],
        real_clear=real, depth_in_prism=np.nan_to_num(inside) >= 3, m3=m3,
        force_blue=fm[:, 0], force_silver=fm[:, 1], force_abs_blue=fabs[:, 0], force_abs_silver=fabs[:, 1],
        span_max_excess=np.nanmax(np.where(np.isfinite(span), span, -np.inf), 1), span_over=span_over,
        span_01=span[:, 0], hand_speed=np.nanmax(sp[:, 2:], 1) if np.isfinite(sp).any() else np.full(n, np.nan),
        robot_speed=np.nanmax(sp[:, :2], 1) if np.isfinite(sp).any() else np.full(n, np.nan),
        final_speed=np.nan_to_num(np.linalg.norm(c['final'], axis=2)).max(1),
        controller_ms=c['controller_ms'])
    rows['span_max_excess'] = np.where(np.isfinite(rows['span_max_excess']), rows['span_max_excess'], np.nan)
    rows['ft_blue_ok'], rows['ft_silver_ok'] = np.isfinite(fm[:, 0]), np.isfinite(fm[:, 1])
    rows['dt'] = np.minimum(np.diff(t, append=t[-1] + np.median(np.diff(t)) if n > 1 else t[-1] + 1 / 15), MAX_DT)
    rows['input_degraded'] = rows['grip_missing'] | ha.any(1) | cam['blue_wrist'] | cam['overhead'] | cam['silver_wrist']
    rows['clearance_lost'] = np.nan_to_num(real, nan=np.inf) < margin
    rows['load_over'] = np.stack([np.nan_to_num(fm[:, i]) > LIMIT[i] for i in range(2)], 1).any(1)
    rows['twin_force_over'] = (np.nan_to_num(x['tension'][:, 0]) > LIMIT[0]) | (np.nan_to_num(x['tension'][:, 1]) > LIMIT[1])
    rows['input_loss'] = rows['grip_missing'] | ha.any(1)
    rows['condition'] = np.select(
        [~dm, ~enabled, rows['input_degraded'], rows['settling'], rows['relaxed_hard'], rows['relaxed_soft'],
         rows['guard_limited'], rows['guard_acting'], m5], CONDITIONS[:-1], default='nominal')
    meta = dict(cfg, margin=margin, delay=delay, deadman=dmi, cameras=used, bag_s=float(b['deadman_t'][-1] - b['deadman_t'][0])
                if len(b['deadman_t']) else np.nan)
    return rows, meta


# ------------------------------------------------------------------------------------------------ episodes
def episodes(t, dt, on, merge=MERGE_S, min_s=0.):
    idx = np.flatnonzero(on)
    out = []
    if not len(idx):
        return out
    s = e = idx[0]
    for i in idx[1:]:
        if t[i] - (t[e] + dt[e]) < merge:
            e = i
        else:
            out.append((s, e))
            s = e = i
    out.append((s, e))
    return [(a, b) for a, b in out if t[b] + dt[b] - t[a] >= min_s]


def share(r, key, sel):
    v = np.asarray(r[key])[sel]
    return round(float(np.mean(v)), 3) if len(v) else ''


def nanstat(f, v):
    v = np.asarray(v, float)
    v = v[np.isfinite(v)]
    return round(float(f(v)), 4) if len(v) else ''


def describe(kind, r, meta, a, b):
    t, dt = r['t'], r['dt']
    pre = (t >= t[a] - TAU) & (t <= t[b] + dt[b])
    during = np.zeros(len(t), bool)
    during[a:b + 1] = True
    t0 = meta['deadman'][0][0] - meta['delay'] if meta['deadman'] else t[0]
    e = dict(run=r['run'][0], config=meta['label'], sheet=meta['sheet'], control=meta['control'], kind=kind,
             start_s=round(float(t[a] - t0), 2), end_s=round(float(t[b] + dt[b] - t0), 2),
             duration_s=round(float(t[b] + dt[b] - t[a]), 2), start_epoch=round(float(t[a]), 2))
    # outcome during the incident
    e.update(real_clear_min=nanstat(np.min, r['real_clear'][during]),
             prism_frames=int(np.sum(r['depth_in_prism'][during])),
             force_blue_max=nanstat(np.max, r['force_blue'][during]),
             force_silver_max=nanstat(np.max, r['force_silver'][during]),
             span_excess_max=nanstat(np.max, r['span_max_excess'][during]))
    # what the twin saw ([start - TAU, end])
    e.update(twin_clear_min=nanstat(np.min, r['twin_clear'][pre]),
             twin_saw_clearance=bool(np.nanmin(np.r_[r['twin_clear'][pre], np.inf]) < meta['margin']),
             twin_force_blue_max=nanstat(np.max, r['twin_force_blue'][pre]),
             twin_force_silver_max=nanstat(np.max, r['twin_force_silver'][pre]),
             twin_saw_force=bool((np.nan_to_num(r['twin_force_blue'][pre]) > LIMIT[0]).any()
                                 | (np.nan_to_num(r['twin_force_silver'][pre]) > LIMIT[1]).any()),
             m3_median=nanstat(np.median, r['m3'][pre]))
    # what the system did and what limited it
    for k in ('cbf_acting', 'relaxed_soft', 'relaxed_hard', 'settling', 'row_clear_violated', 'row_tension_violated',
              'row_strain_violated', 'above_cap', 'guard_acting', 'guard_limited', 'guard_opposing', 'grip_missing',
              'hand_left_absent', 'hand_right_absent', 'cam_blue_down', 'cam_overhead_down', 'cam_silver_down'):
        e[k] = share(r, k, pre)
    e.update(cbf_change_p95=nanstat(lambda v: np.percentile(v, 95), r['cbf_change'][pre]),
             hand_speed_p95=nanstat(lambda v: np.percentile(v, 95), r['hand_speed'][pre]),
             robot_speed_p95=nanstat(lambda v: np.percentile(v, 95), r['robot_speed'][pre]),
             replaced=bool(r['replaced'][pre].any()))
    e['reading'] = reading(kind, e, meta)
    return e


def reading(kind, e, meta):
    """One descriptive reading per incident (protocol §4); all labels stay in the row. An association, not a cause."""
    if (e['grip_missing'] or 0) >= .5:
        return 'input loss (arms stopped on a missing grip)'
    if (e['settling'] or 0) >= .5:
        return 'twin settling after a placement (force/strain rows off)'
    if kind == 'clearance_lost':
        if not meta['cbf']:
            return 'CBF off (baseline)'
        if not e['twin_saw_clearance']:
            return 'twin error: twin clearance stayed above the margin'
        comp = max(e['guard_acting'] or 0, e['guard_limited'] or 0, e['row_tension_violated'] or 0,
                   e['row_strain_violated'] or 0)
        if (e['relaxed_soft'] or 0) + (e['relaxed_hard'] or 0) >= .25 and comp >= .25:
            return 'twin saw it; CBF relaxed with another limit active (guard / force / strain rows)'
        if (e['relaxed_soft'] or 0) >= .25 and (e['hand_speed_p95'] or 0) > CAP:
            return 'twin saw it; CBF relaxed, hands faster than the robot cap'
        if (e['relaxed_soft'] or 0) >= .25:
            return 'twin saw it; CBF relaxed, no other limit'
        return 'twin saw it; CBF feasible (residual gap: twin error or margin)'
    if kind in ('load_over_limit', 'twin_force_over'):
        if not meta['force']:
            return 'no force rows in this configuration' + (' (distance guard on)' if meta['guard'] else '')
        if kind == 'load_over_limit' and not e['twin_saw_force']:
            return 'force rows on; twin force stayed under the limit (twin under-predicted)'
        if (e['relaxed_hard'] or 0) >= .25:
            return 'force rows on; twin saw it; rows relaxed (infeasible with the other rows)'
        return 'force rows on; twin saw it; CBF feasible (acted, limit still passed)'
    if kind == 'span_over':
        if meta['guard']:
            return 'distance guard on' + ('; guard limited' if (e['guard_limited'] or 0) >= .25 else '')
        return 'no distance guard' + ('; force rows on' if meta['force'] else '')
    if kind == 'input_loss':
        return 'hand absent' if (e['hand_left_absent'] or 0) + (e['hand_right_absent'] or 0) else 'grip missing'
    return ''


# ------------------------------------------------------------------------------------------------ steps
def write_csv(path, rows):
    keys = list(dict.fromkeys(k for r in rows for k in r))
    opener = gzip.open if str(path).endswith('.gz') else open
    with opener(path, 'wt', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def run_step(a):
    OUT.mkdir(parents=True, exist_ok=True)
    rs = runs()
    if a.only:
        rs = [r for r in rs if r.name in a.only]
    upd, eps, cond_rows, run_rows, failed = [], [], [], [], []
    for run in rs:
        try:
            r, meta = table(run)
        except Exception as ex:  # noqa: BLE001
            failed.append((run.id, repr(ex)))
            print(f'{run.id}: FAILED {ex!r}')
            continue
        t, dt = r['t'], r['dt']
        win = r['window']
        t0 = meta['deadman'][0][0] - meta['delay'] if meta['deadman'] else t[0]
        keys = [k for k in r if k != 'run']
        for i in range(len(t)):
            row = dict(run=run.id, config=meta['label'], t_rel=round(float(t[i] - t0), 3))
            for k in keys:
                v = r[k][i]
                row[k] = (round(float(v), 4) if isinstance(v, (float, np.floating)) and np.isfinite(v) else
                          '' if isinstance(v, (float, np.floating)) else bool(v) if isinstance(v, np.bool_) else v)
            upd.append(row)
        defs = dict(
            clearance_lost=(r['clearance_lost'] & win, 0.), load_over_limit=(r['load_over'] & win, LOAD_MIN_S),
            twin_force_over=(r['twin_force_over'] & win, 0.), span_over=(r['span_over'] & win, SPAN_MIN_S),
            input_loss=(r['input_loss'] & win, INPUT_MIN_S))
        n_ep = {}
        for kind, (on, mn) in defs.items():
            ep = episodes(t, dt, on, min_s=mn)
            n_ep[kind] = len(ep)
            for s, e in ep:
                eps.append(describe(kind, r, meta, s, e))
        wsec = float(dt[win].sum())
        base = dict(run=run.id, config=meta['label'], sheet=meta['sheet'], activity=meta['activity'],
                    control=meta['control'])
        for k in CONDITIONS:
            m = r['condition'] == k
            cond_rows.append(dict(base, condition=k, seconds=round(float(dt[m].sum()), 2),
                                  clearance_lost_s=round(float(dt[m & r['clearance_lost']].sum()), 2),
                                  prism_s=round(float(dt[m & r['depth_in_prism']].sum()), 2),
                                  load_over_s=round(float(dt[m & r['load_over']].sum()), 2),
                                  twin_force_over_s=round(float(dt[m & r['twin_force_over']].sum()), 2),
                                  span_over_s=round(float(dt[m & r['span_over']].sum()), 2)))
        q = lambda v, p: nanstat(lambda x: np.percentile(x, p), np.asarray(v)[win])  # noqa: E731
        run_rows.append(dict(
            base, fit=meta['fit'], nudge=meta['nudge'], shape=meta['shape'], obstacle=meta['obstacle'],
            force_limits=meta['force_limits'] or '', strain=meta['strain'], cameras='+'.join(meta['cameras']),
            note=meta['note'], start=run.start, window_s=round(wsec, 1),
            commanding_s=round(float(dt[r['commanding']].sum()), 1),
            real_clear_min=nanstat(np.min, r['real_clear'][win]), real_clear_p5=q(r['real_clear'], 5),
            twin_clear_min=nanstat(np.min, r['twin_clear'][win]),
            clearance_lost_s=round(float(dt[win & r['clearance_lost']].sum()), 2),
            prism_frames=int((win & r['depth_in_prism']).sum()),
            force_blue_p95=q(r['force_blue'], 95), force_blue_max=nanstat(np.max, r['force_blue'][win]),
            force_silver_p95=q(r['force_silver'], 95), force_silver_max=nanstat(np.max, r['force_silver'][win]),
            force_abs_blue_p95=q(r['force_abs_blue'], 95), force_abs_silver_p95=q(r['force_abs_silver'], 95),
            ft_blue_coverage=share(r, 'ft_blue_ok', win), ft_silver_coverage=share(r, 'ft_silver_ok', win),
            load_over_s=round(float(dt[win & r['load_over']].sum()), 2),
            twin_force_blue_p95=q(r['twin_force_blue'], 95), twin_force_silver_p95=q(r['twin_force_silver'], 95),
            twin_force_over_s=round(float(dt[win & r['twin_force_over']].sum()), 2),
            span_excess_p95=q(r['span_max_excess'], 95), span_over_s=round(float(dt[win & r['span_over']].sum()), 2),
            m3_median=nanstat(np.median, r['m3'][win]), hand_speed_p95=q(r['hand_speed'], 95),
            relaxed_soft=share(r, 'relaxed_soft', win), relaxed_hard=share(r, 'relaxed_hard', win),
            cbf_acting=share(r, 'cbf_acting', win), guard_acting=share(r, 'guard_acting', win),
            input_degraded=share(r, 'input_degraded', win), settling=share(r, 'settling', win),
            controller_ms_p95=q(r['controller_ms'], 95), replaced=int(r['replaced'][win].sum()),
            **{f'n_{k}': v for k, v in n_ep.items()}))
        print(f"{run.id:24s} {meta['label'][:70]:70s} window {wsec:6.1f} s  " +
              ' '.join(f'{k[:6]}={v}' for k, v in n_ep.items()))
    write_csv(OUT / 'updates.csv.gz', upd)
    write_csv(OUT / 'episodes.csv', eps)
    write_csv(OUT / 'condition_time.csv', cond_rows)
    write_csv(OUT / 'runs.csv', run_rows)
    pooled = pool(run_rows, cond_rows, eps)
    write_csv(OUT / 'config_time.csv', pooled)
    (OUT / 'summary.json').write_text(json.dumps(dict(
        runs=len(rs) - len(failed), failed=failed, excluded=EXCLUDED, updates=len(upd), episodes=len(eps),
        params=dict(tau=TAU, merge_s=MERGE_S, hand_age=HAND_AGE, cam_age=CAM_AGE, ft_win=FT_WIN, load_min_s=LOAD_MIN_S,
                    limit=LIMIT.tolist(), slip=SLIP.tolist(), span_delta=SPAN_DELTA, span_min_s=SPAN_MIN_S,
                    v_act=metrics.P.v_act, precedence=list(CONDITIONS))), indent=1, default=str))
    write_provenance(OUT, step='hw2 run', params=dict(tau=TAU, merge_s=MERGE_S, limit=LIMIT.tolist(),
                                                       slip=SLIP.tolist(), ft_win=FT_WIN), runs=rs)
    print(f'{len(rs) - len(failed)} runs, {len(upd)} updates, {len(eps)} episodes; failed: {failed or "none"}')


def pool(run_rows, cond_rows, eps):
    out = []
    for cfg in sorted({r['config'] for r in run_rows}):
        rr = [r for r in run_rows if r['config'] == cfg]
        cr = [r for r in cond_rows if r['config'] == cfg]
        er = [e for e in eps if e['config'] == cfg]
        win = sum(r['window_s'] for r in rr)
        row = dict(config=cfg, runs=len(rr), run_ids=' '.join(r['run'] for r in rr), window_s=round(win, 1))
        for k in CONDITIONS[2:]:
            sec = sum(c['seconds'] for c in cr if c['condition'] == k)
            row[f'share_{k}'] = round(sec / win, 4) if win else ''
        for k in ('clearance_lost_s', 'load_over_s', 'twin_force_over_s', 'span_over_s'):
            row[k] = round(sum(r[k] for r in rr), 2)
            row[k.replace('_s', '_share')] = round(row[k] / win, 4) if win else ''
        row['prism_frames'] = sum(r['prism_frames'] for r in rr)
        for kind in EPISODE_KINDS:
            n = sum(1 for e in er if e['kind'] == kind)
            row[f'n_{kind}'] = n
            row[f'{kind}_per_min'] = round(n / (win / 60), 2) if win else ''
        out.append(row)
    return out


# ------------------------------------------------------------------------------------------------ report
def group_of(r):
    """Comparison group of a run row: the carry configuration without the nudging variant (7 Dec kept apart: one
    evening, the cameras of the first fit), each sheet-B run on its own (four different setups)."""
    if r['activity'] != 'carry':
        return None
    if r['sheet'] == 'B':
        return f"B {r['control']} ({r['run'].split('/')[1]})"
    if 'distorted' in r['config']:
        return 'A CBF + force rows 3.5/7 N, distorted+refit cell'
    if r['run'].startswith('12-07'):
        return 'A CBF + distance guard, 7 Dec (G2 nudging)'
    return f"A {r['control']}"


def report_step(_a):
    runs_ = list(csv.DictReader(open(OUT / 'runs.csv')))
    eps = list(csv.DictReader(open(OUT / 'episodes.csv')))
    f = lambda x: float(x) if x not in ('', None) else np.nan  # noqa: E731
    groups = {}
    for r in runs_:
        g = group_of(r)
        if g:
            groups.setdefault(g, []).append(r)
    rows = []
    for g, rr in groups.items():
        w = sum(f(r['window_s']) for r in rr)
        wm = lambda k: sum(f(r[k]) * f(r['window_s']) for r in rr if np.isfinite(f(r[k]))) / w  # noqa: E731
        med = lambda k: np.nanmedian([f(r[k]) for r in rr]) if any(np.isfinite(f(r[k])) for r in rr) else np.nan  # noqa: E731
        mx = lambda k: np.nanmax([f(r[k]) for r in rr]) if any(np.isfinite(f(r[k])) for r in rr) else np.nan  # noqa: E731
        ids = {r['run'] for r in rr}
        ge = [e for e in eps if e['run'] in ids]
        row = dict(group=g, runs=len(rr), run_ids=' '.join(sorted(r['run'].split('/')[1] for r in rr)),
                   commanded_min=round(w / 60, 2),
                   cbf_acting=round(wm('cbf_acting'), 3), relaxed_soft=round(wm('relaxed_soft'), 3),
                   relaxed_hard=round(wm('relaxed_hard'), 3), guard_acting=round(wm('guard_acting'), 3),
                   input_degraded=round(wm('input_degraded'), 3),
                   clearance_lost_share=round(sum(f(r['clearance_lost_s']) for r in rr) / w, 4),
                   prism_frames=sum(int(r['prism_frames']) for r in rr),
                   runs_with_prism=sum(int(r['prism_frames']) > 0 for r in rr),
                   real_clear_p5_median=round(med('real_clear_p5'), 4), real_clear_min=round(np.nanmin([f(r['real_clear_min']) for r in rr]), 4) if any(np.isfinite(f(r['real_clear_min'])) for r in rr) else '',
                   load_over_share=round(sum(f(r['load_over_s']) for r in rr) / w, 4),
                   load_blue_p95_median=round(med('force_blue_p95'), 2), load_silver_p95_median=round(med('force_silver_p95'), 2),
                   load_blue_max=round(mx('force_blue_max'), 2), load_silver_max=round(mx('force_silver_max'), 2),
                   twin_blue_p95_median=round(med('twin_force_blue_p95'), 2),
                   twin_silver_p95_median=round(med('twin_force_silver_p95'), 2),
                   twin_force_over_share=round(sum(f(r['twin_force_over_s']) for r in rr) / w, 4),
                   span_over_share=round(sum(f(r['span_over_s']) for r in rr) / w, 4),
                   m3_median_mm=round(1000 * med('m3_median'), 1),
                   hand_speed_p95_median=round(med('hand_speed_p95'), 3))
        for kind in EPISODE_KINDS:
            ke = [e for e in ge if e['kind'] == kind]
            row[f'n_{kind}'] = len(ke)
            row[f'{kind}_per_min'] = round(len(ke) / (w / 60), 2)
        rows.append(row)
    write_csv(OUT / 'groups.csv', rows)
    # readings: per group and kind, count and seconds of each descriptive reading
    rd = []
    for g, rr in groups.items():
        ids = {r['run'] for r in rr}
        for kind in EPISODE_KINDS:
            ke = [e for e in eps if e['run'] in ids and e['kind'] == kind]
            for reading in sorted({e['reading'] for e in ke}):
                sel = [e for e in ke if e['reading'] == reading]
                rd.append(dict(group=g, kind=kind, reading=reading, episodes=len(sel),
                               seconds=round(sum(f(e['duration_s']) for e in sel), 1),
                               share_of_kind=round(len(sel) / len(ke), 3)))
    write_csv(OUT / 'readings.csv', rd)
    write_provenance(OUT, step='hw2 report', params=dict(groups='group_of'), inputs=[OUT / 'runs.csv', OUT / 'episodes.csv'])
    for r in rows:
        print(r)


# ------------------------------------------------------------------------------------------------ figure
def figure_step(a):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rows = list(csv.DictReader(gzip.open(OUT / 'updates.csv.gz', 'rt')))
    eps = list(csv.DictReader(open(OUT / 'episodes.csv')))
    meta = {r['run']: r for r in csv.DictReader(open(OUT / 'runs.csv'))}
    f = lambda k: np.array([float(r[k]) if r[k] not in ('', 'True', 'False') else  # noqa: E731
                            (1. if r[k] == 'True' else 0. if r[k] == 'False' else np.nan) for r in rows])
    win = f('window') > 0
    run = np.array([r['run'] for r in rows])
    keep = win & np.array([meta[x]['activity'] == 'carry' for x in run])
    dt = f('dt')
    x = np.cumsum(np.where(keep, dt, 0)) - np.where(keep, dt, 0)
    cols = dict(t=f('t'), twin_clear=f('twin_clear'), real_clear=f('real_clear'), fb=f('force_blue'),
                fs=f('force_silver'), tfb=f('twin_force_blue'), tfs=f('twin_force_silver'),
                span=f('span_max_excess'), soft=f('relaxed_soft'), hard=f('relaxed_hard'), settle=f('settling'),
                guard=f('guard_acting'), cbfa=f('cbf_acting'), inp=f('input_degraded'), prism=f('depth_in_prism'))
    controls = sorted({meta[r]['control'] for r in set(run[keep])})
    cmap = plt.get_cmap('tab10')
    ccol = {c: cmap(i % 10) for i, c in enumerate(controls)}
    total = x[keep][-1] if keep.any() else 0
    chunk = a.chunk
    k = 0
    for start in np.arange(0, total, chunk):
        sel = keep & (x >= start) & (x < start + chunk)
        if not sel.any():
            continue
        k += 1
        fig, ax = plt.subplots(5, 1, figsize=(16, 11), sharex=True,
                               gridspec_kw=dict(height_ratios=[.6, 1, 1.4, 1.4, 1]))
        xs = x[sel]
        rid = run[sel]
        for r_ in dict.fromkeys(rid):
            m = rid == r_
            ax[0].axvspan(xs[m][0], xs[m][-1], color=ccol[meta[r_]['control']], alpha=.6, lw=0)
            ax[0].text((xs[m][0] + xs[m][-1]) / 2, .5, f"{r_.split('/')[1]}\n{meta[r_]['sheet']} nudge {meta[r_]['nudge']}",
                       ha='center', va='center', fontsize=6)
            for axi in ax[1:]:
                axi.axvline(xs[m][0], color='k', lw=.5, alpha=.4)
        ax[0].set_yticks([])
        ax[0].set_ylabel('run')
        lane = [('cbf acting', cols['cbfa'], 'tab:green'), ('relaxed soft', cols['soft'], 'tab:orange'),
                ('relaxed hard', cols['hard'], 'tab:red'), ('settling', cols['settle'], 'tab:purple'),
                ('guard acting', cols['guard'], 'tab:blue'), ('input degraded', cols['inp'], 'k')]
        for j, (name, v, col) in enumerate(lane):
            ax[1].fill_between(xs, j, j + .8 * (v[sel] > 0), step='post', color=col, lw=0)
        ax[1].set_yticks(np.arange(len(lane)) + .4)
        ax[1].set_yticklabels([n for n, *_ in lane], fontsize=7)
        ax[2].plot(xs, cols['twin_clear'][sel] * 100, lw=.7, label='twin clearance')
        ax[2].plot(xs, cols['real_clear'][sel] * 100, '.', ms=1.5, label='real clearance (depth)')
        ax[2].axhline(9.5, color='r', lw=.6, ls='--')
        ax[2].axhline(0, color='k', lw=.6)
        pm = sel & (cols['prism'] > 0)
        ax[2].plot(x[pm], np.zeros(pm.sum()), 'rx', ms=3, label='depth inside the box')
        ax[2].set_ylim(-15, 40)
        ax[2].set_ylabel('clearance (cm)')
        ax[2].legend(fontsize=7, loc='upper right')
        ax[3].plot(xs, cols['fb'][sel], lw=.6, color='tab:blue', label='Blue measured')
        ax[3].plot(xs, cols['fs'][sel], lw=.6, color='tab:gray', label='Silver measured')
        ax[3].plot(xs, cols['tfb'][sel], lw=.6, ls=':', color='tab:blue', label='Blue twin')
        ax[3].plot(xs, cols['tfs'][sel], lw=.6, ls=':', color='tab:gray', label='Silver twin')
        ax[3].axhline(LIMIT[0], color='tab:blue', lw=.6, ls='--')
        ax[3].axhline(LIMIT[1], color='tab:gray', lw=.6, ls='--')
        ax[3].set_ylim(0, 15)
        ax[3].set_ylabel('grip force (N)')
        ax[3].legend(fontsize=7, loc='upper right', ncol=2)
        ax[4].plot(xs, cols['span'][sel] * 100, lw=.6, color='tab:brown')
        ax[4].axhline(3, color='r', lw=.6, ls='--')
        ax[4].set_ylim(-20, 15)
        ax[4].set_ylabel('span - rest (cm)')
        ax[4].set_xlabel('commanded time, all carries end to end (s)')
        for e in eps:
            if e['run'] not in set(rid):
                continue
            m = (run == e['run']) & keep
            tt = cols['t'][m]
            xx = x[m]
            if not len(tt):
                continue
            a0 = np.interp(float(e['start_epoch']), tt, xx)
            a1 = a0 + float(e['duration_s'])
            axi = {'clearance_lost': 2, 'load_over_limit': 3, 'twin_force_over': 3, 'span_over': 4}.get(e['kind'])
            if axi is not None:
                ax[axi].axvspan(a0, a1, color='r' if e['kind'] != 'twin_force_over' else 'y', alpha=.15, lw=0)
        ax[-1].set_xlim(xs[0], xs[-1])
        handles = [plt.Rectangle((0, 0), 1, 1, color=ccol[c], alpha=.6) for c in controls]
        fig.legend(handles, controls, loc='upper center', ncol=3, fontsize=7)
        fig.tight_layout(rect=(0, 0, 1, .95))
        fig.savefig(OUT / f'timeline_{k:02d}.png', dpi=110)
        plt.close(fig)
    print(f'{k} timeline figures in {OUT}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='step', required=True)
    p = sub.add_parser('run')
    p.add_argument('--only', nargs='*', default=None)
    p.set_defaults(func=run_step)
    p = sub.add_parser('report')
    p.set_defaults(func=report_step)
    p = sub.add_parser('figure')
    p.add_argument('--chunk', type=float, default=600.)
    p.set_defaults(func=figure_step)
    a = ap.parse_args()
    a.func(a)


if __name__ == '__main__':
    main()
