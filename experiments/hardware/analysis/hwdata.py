"""Loaders for the RA-L analyses (docs/fabric-analysis-procedure.md §3, §6.3): run folder, fabric_hw_data, bag;
time alignment, commanded windows, filters.

Times are epoch seconds (float) everywhere in this module. CBF records and twin.npz are in twin time (the twin runs
`delay_sec` behind wall time); depth and bag stamps are capture or publish times (wall). A twin quantity at twin time t
describes the same physical moment as a depth frame captured at t; a command computed for twin time t was sent at wall
time t + delay_sec.

Bag signals are extracted once per run into WORK/cache/<day>_<run>/bag.npz (needs the ROS environment:
`fabric_run.sh paper ...` provides it).
"""
import gzip
import json
from functools import lru_cache
from pathlib import Path

import numpy as np
import yaml

import catalog

CACHE = catalog.WORK / 'cache'
PAIRS = ('01', '02', '13', '03', '12')     # stretch-guard pair names (procedure §3.3), in this column order
PAIR_CORNERS = {'01': (0, 1), '02': (0, 2), '13': (1, 3), '03': (0, 3), '12': (1, 2)}
G_STATUS = {'feasible': 0, 'speed_limited': 1, 'missing grips': 2}
C_STATUS = {'feasible': 0, 'relaxed_soft': 1, 'relaxed_hard': 2, 'solver_failure': 3}
MISSING_GRIP = 'a grip measurement is missing'


def cache_dir(run):
    d = CACHE / f'{run.day}_{run.name}'
    d.mkdir(parents=True, exist_ok=True)
    return d


def data_file(run, name, required=True):
    for folder in (run.folder, run.data):
        if (folder / name).exists():
            return folder / name
    if required:
        raise FileNotFoundError(f'{name} not found for {run.id}')
    return None


# ------------------------------------------------------------------------------------------------ configuration
@lru_cache(maxsize=None)
def cell(run, name):
    """A file of the run's own cell snapshot (never experiments/hardware/cell)."""
    path = run.folder / 'cell' / name
    return yaml.safe_load(path.read_text()) if path.exists() else {}


def twin_cfg(run):
    return cell(run, 'twin.yaml')


def delay_sec(run):
    return float((twin_cfg(run).get('runtime') or {}).get('delay_sec', .15))


def margin(run):
    return float((twin_cfg(run).get('cbf') or {}).get('margin_m', .095))


def boxes(run):
    """{'blue': (min, max), 'silver': (min, max)}, gain per s: the bridges' workspace walls (cell/bridge.yaml)."""
    b = cell(run, 'bridge.yaml')
    common = b.get('common', {})
    out = {r: (np.array(b[r].get('workspace_min', common.get('workspace_min')), float),
               np.array(b[r].get('workspace_max', common.get('workspace_max')), float)) for r in ('blue', 'silver')}
    return out, float(common.get('workspace_gain_per_s', 0.)), float(common.get('max_speed_mps', .15))


def obstacle(run):
    return (cell(run, 'obstacle.yaml') or {}).get('obstacle')


def capsule_distance(points, capsule):
    """Distance to the CBF capsule (same as scripts/hw/twin_audit.py)."""
    cx, cy = capsule['center'][:2]
    radius, height = capsule['radius'], capsule['cylinder_height'] + capsule.get('cap_height', 0.)
    rho = np.hypot(points[:, 0] - cx, points[:, 1] - cy)
    dz = points[:, 2] - height
    return np.where(dz > 0, np.where(rho <= radius, dz, np.hypot(rho - radius, dz)), rho - radius)


def inside_polygon(xy, polygon):
    x, y = xy[:, 0], xy[:, 1]
    inside = np.zeros(len(xy), bool)
    for (x1, y1), (x2, y2) in zip(polygon, np.roll(polygon, -1, axis=0)):
        crosses = (y1 > y) != (y2 > y)
        with np.errstate(divide='ignore', invalid='ignore'):
            at = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
        inside ^= crosses & (x < at)
    return inside


def rest_lengths(run):
    """Rest length per grip pair (m) for point grips at the corners: edges 0.84, diagonals 0.84 * sqrt(2)."""
    side = float((twin_cfg(run).get('sheet') or {}).get('width_m', .84))
    return {'01': side, '02': side, '13': side, '03': side * np.sqrt(2), '12': side * np.sqrt(2)}


def guard_slack(run):
    """{pair: slack m}: edges edge_slack_m, diagonals diagonal_slack_m (cell/twin.yaml stretch_guard)."""
    g = twin_cfg(run).get('stretch_guard') or {}
    edge, diag = float(g.get('edge_slack_m', .035)), float(g.get('diagonal_slack_m', .035))
    return {p: (diag if p in ('03', '12') else edge) for p in PAIRS}


# ------------------------------------------------------------------------------------------------ CBF log
def cbf(run):
    """Per CBF update arrays (cached): t (twin time), enabled, missing (grip-missing fault), status (C_STATUS, -1 none),
    slack_soft, slack_hard, clear (twin min clearance), h_min, box_clear, nominal/cbf_out/final/leader (N, 2, 3; Blue,
    Silver), guard_on, g_status (G_STATUS, -1 none), pairs (N, 5 in PAIRS order; NaN when absent), g_min_slack,
    g_violation, g_change, virtual (twin sheet touching: from status log, nearest), controller_ms, qp_ms."""
    cache = cache_dir(run) / 'cbf.npz'
    src = data_file(run, 'twin.cbf.jsonl.gz', required=False) or data_file(run, 'twin.cbf.jsonl')
    if cache.exists() and cache.stat().st_mtime > src.stat().st_mtime:
        return dict(np.load(cache))
    opener = gzip.open if src.suffix == '.gz' else open
    rows = []
    with opener(src, 'rt') as f:
        for line in f:
            try:
                rows.append(json.loads(line))
            except ValueError:
                continue
    rows = [d for d in rows if d.get('twin_time') is not None]
    n = len(rows)
    nan3 = np.full((2, 3), np.nan)

    def vec(d, key):
        v = d.get(key)
        try:
            a = np.array(v, float)
            return a if a.shape == (2, 3) else nan3
        except (TypeError, ValueError):
            return nan3

    def num(v):
        try:
            return float(v)
        except (TypeError, ValueError):
            return np.nan

    out = dict(
        t=np.array([d['twin_time'] for d in rows], float),
        enabled=np.array([bool(d.get('commands_enabled')) for d in rows]),
        missing=np.array([d.get('fault') == MISSING_GRIP for d in rows]),
        fault=np.array([bool(d.get('fault')) for d in rows]),
        status=np.array([C_STATUS.get(d.get('status'), -1) for d in rows], int),
        slack_soft=np.array([num(d.get('slack_soft')) for d in rows]),
        slack_hard=np.array([num(d.get('slack_hard')) for d in rows]),
        clear=np.array([num(d.get('min_clearance')) for d in rows]),
        h_min=np.array([num(d.get('h_min')) for d in rows]),
        box_clear=np.array([num(d.get('box_clearance')) for d in rows]),
        nominal=np.stack([vec(d, 'nominal_velocity') for d in rows]) if n else np.zeros((0, 2, 3)),
        cbf_out=np.stack([vec(d, 'follower_velocity') for d in rows]) if n else np.zeros((0, 2, 3)),
        final=np.stack([vec(d, 'follower_command') for d in rows]) if n else np.zeros((0, 2, 3)),
        leader=np.stack([vec(d, 'leader_velocity') for d in rows]) if n else np.zeros((0, 2, 3)),
        guard_on=np.array([bool((d.get('stretch_guard') or {}).get('enabled')) for d in rows]),
        g_status=np.array([G_STATUS.get((d.get('stretch_guard') or {}).get('status'), -1) for d in rows], int),
        pairs=np.array([[num(((d.get('stretch_guard') or {}).get('pairs') or {}).get(p)) for p in PAIRS] for d in rows]
                       ).reshape(n, len(PAIRS)),
        g_min_slack=np.array([num((d.get('stretch_guard') or {}).get('min_slack_m')) for d in rows]),
        g_violation=np.array([num((d.get('stretch_guard') or {}).get('violation_mps')) for d in rows]),
        g_change=np.array([num((d.get('stretch_guard') or {}).get('change_mps')) for d in rows]),
        controller_ms=np.array([num(d.get('controller_ms')) for d in rows]),
        qp_ms=np.array([num(d.get('qp_ms')) for d in rows]),
    )
    np.savez(cache, **out)
    return out


def status_log(run, keys=('virtual_collision', 'capsule_clearance_m', 'error_p50_m', 'frame_ms_p50', 'frame_ms_p95',
                          'cbf_ms_p95', 'lag_sec', 'skipped_frames', 'stale_grip_frames')):
    """twin.status.jsonl as arrays: t (the record's stamp, epoch s) and the requested `values` keys (NaN if absent)."""
    path = data_file(run, 'twin.status.jsonl', required=False)
    t, cols = [], {k: [] for k in keys}
    if path is None:
        return dict(t=np.zeros(0), **{k: np.zeros(0) for k in keys})
    for line in open(path):
        try:
            d = json.loads(line)
        except ValueError:
            continue
        v = d.get('values') or {}
        if d.get('stamp_ns') is None:
            continue
        t.append(d['stamp_ns'] / 1e9)
        for k in keys:
            x = v.get(k)
            if isinstance(x, bool) or (isinstance(x, str) and x.lower() in ('true', 'false')):
                x = float(x if isinstance(x, bool) else x.lower() == 'true')
            try:
                cols[k].append(float(x))
            except (TypeError, ValueError):
                cols[k].append(np.nan)
    return dict(t=np.array(t), **{k: np.array(v) for k, v in cols.items()})


# ------------------------------------------------------------------------------------------------ twin and depth
def twin(run):
    return np.load(data_file(run, 'twin.npz'))


def depth(run):
    """twin.depth.npz with offsets: frame j's points are points[offsets[j]:offsets[j+1]]; t = capture time (s)."""
    d = dict(np.load(data_file(run, 'twin.depth.npz')))
    d['offsets'] = np.r_[0, np.cumsum(d['counts'])]
    d['t'] = d['stamps_ns'] / 1e9
    return d


def corners(run):
    """Twin grips (twin time, s) and (F, 4, 3): 0 Blue, 1 Silver (raw TF), 2 right hand, 3 left hand (pulled into reach)."""
    tw = twin(run)
    return tw['corners_ns'] / 1e9, tw['corners'].astype(float)


# ------------------------------------------------------------------------------------------------ bag
BAG_TOPICS = ('/tablet_gui/deadman', '/tablet_gui/e_stop', '/fabric/twin/enable_commands', '/oarbot_blue/fabric_cbf/arm',
              '/oarbot_silver/fabric_cbf/arm', '/fabric/hand_states', '/oarbot_blue/force_torque_calibrated',
              '/oarbot_silver/force_torque_calibrated', '/nuc/preview/rgb/image_raw',
              '/nuc/fabric/gloves', '/oarbot_blue/azure_kinect/fabric/gloves', '/oarbot_silver/azure_kinect/fabric/gloves',
              '/nuc/fabric/observations', '/oarbot_blue/azure_kinect/fabric/observations',
              '/oarbot_silver/azure_kinect/fabric/observations')


def bag_path(run):
    return run.data / 'bag' / 'bag_0.mcap'


def bag_reader(run, topics):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_path(run)), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    present = [t for t in topics if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=present))
    classes = {t: get_message(types[t]) for t in present}
    while reader.has_next():
        topic, data, ts = reader.read_next()
        yield topic, deserialize_message(data, classes[topic]), ts / 1e9


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def bag(run):
    """Bag signals (cached): deadman_t/deadman, estop_t/estop, enable_t/enable, arm_{blue,silver}_t/..., hands_t (stamp)
    with hands (N, 2, 3) left then right (NaN when not in the message), hands_vel; ft_{blue,silver}_t and (N, 6);
    preview_t (image header stamps); gloves_<cam>_t with gloves_<cam>_n (hands detected); obs_<cam>_t (observations)."""
    cache = cache_dir(run) / 'bag.npz'
    if cache.exists() and cache.stat().st_mtime > bag_path(run).stat().st_mtime:
        return dict(np.load(cache))
    acc = {k: [] for k in ('deadman', 'estop', 'enable', 'arm_blue', 'arm_silver', 'hands', 'ft_blue', 'ft_silver',
                           'preview', 'gloves_nuc', 'gloves_blue', 'gloves_silver', 'obs_nuc', 'obs_blue', 'obs_silver')}
    bools = {'/tablet_gui/deadman': 'deadman', '/tablet_gui/e_stop': 'estop', '/fabric/twin/enable_commands': 'enable',
             '/oarbot_blue/fabric_cbf/arm': 'arm_blue', '/oarbot_silver/fabric_cbf/arm': 'arm_silver'}
    cams = {'/nuc/': 'nuc', '/oarbot_blue/': 'blue', '/oarbot_silver/': 'silver'}
    for topic, m, ts in bag_reader(run, BAG_TOPICS):
        if topic in bools:
            acc[bools[topic]].append((ts, float(m.data)))
        elif topic == '/fabric/hand_states':
            row = np.full(13, np.nan)
            row[0] = stamp(m.header)
            for h in m.hands:
                i = 0 if h.hand_id == 'human_left' else 1 if h.hand_id == 'human_right' else None
                if i is None:
                    continue
                row[1 + 3 * i:4 + 3 * i] = (h.position.x, h.position.y, h.position.z)
                row[7 + 3 * i:10 + 3 * i] = (h.velocity.x, h.velocity.y, h.velocity.z)
            acc['hands'].append(row)
        elif topic.endswith('force_torque_calibrated'):
            w = m.wrench
            acc['ft_blue' if 'blue' in topic else 'ft_silver'].append(
                (stamp(m.header), w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z))
        elif topic == '/nuc/preview/rgb/image_raw':
            acc['preview'].append((stamp(m.header), ts))
        elif topic.endswith('/fabric/gloves'):
            cam = next(v for k, v in cams.items() if topic.startswith(k))
            acc[f'gloves_{cam}'].append((stamp(m.header), len(m.hands)))
        elif topic.endswith('/fabric/observations'):
            cam = next(v for k, v in cams.items() if topic.startswith(k))
            acc[f'obs_{cam}'].append((stamp(m.header), ts))
    out = {}
    for k in ('deadman', 'estop', 'enable', 'arm_blue', 'arm_silver'):
        a = np.array(acc[k], float).reshape(-1, 2)
        out[f'{k}_t'], out[k] = a[:, 0], a[:, 1]
    h = np.array(acc['hands'], float).reshape(-1, 13)
    out['hands_t'], out['hands'], out['hands_vel'] = h[:, 0], h[:, 1:7].reshape(-1, 2, 3), h[:, 7:13].reshape(-1, 2, 3)
    for k in ('ft_blue', 'ft_silver'):
        a = np.array(acc[k], float).reshape(-1, 7)
        out[f'{k}_t'], out[k] = a[:, 0], a[:, 1:]
    a = np.array(acc['preview'], float).reshape(-1, 2)
    out['preview_t'], out['preview_recv'] = a[:, 0], a[:, 1]
    for k in ('gloves_nuc', 'gloves_blue', 'gloves_silver', 'obs_nuc', 'obs_blue', 'obs_silver'):
        a = np.array(acc[k], float).reshape(-1, 2)
        out[f'{k}_t'], out[f'{k}_v'] = a[:, 0], a[:, 1]
    np.savez(cache, **out)
    return out


def preview_image(run, t, max_dt=.2):
    """The overhead preview image (H, W, 3 RGB uint8) nearest to wall time t, and its stamp; None if none within max_dt."""
    best, best_dt, best_stamp = None, max_dt, None
    for topic, m, ts in bag_reader(run, ('/nuc/preview/rgb/image_raw',)):
        dt = abs(stamp(m.header) - t)
        if dt < best_dt:
            best, best_dt, best_stamp = m, dt, stamp(m.header)
        elif stamp(m.header) > t + max_dt:
            break
    if best is None:
        return None, None
    return image_array(best), best_stamp


def preview_images(run, times, max_dt=.2):
    """Nearest preview image for each wall time in `times` (one pass over the bag): list of (image or None, stamp)."""
    times = np.asarray(times, float)
    best = [None] * len(times)
    best_dt = np.full(len(times), max_dt)
    stamps = np.full(len(times), np.nan)
    for topic, m, ts in bag_reader(run, ('/nuc/preview/rgb/image_raw',)):
        s = stamp(m.header)
        dt = np.abs(times - s)
        better = dt < best_dt
        if better.any():
            img = image_array(m)
            for i in np.flatnonzero(better):
                best[i], best_dt[i], stamps[i] = img, dt[i], s
    return list(zip(best, stamps))


def image_array(m):
    a = np.frombuffer(bytes(m.data), np.uint8)
    if m.encoding in ('rgb8', 'bgr8'):
        a = a.reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        return a[..., ::-1].copy() if m.encoding == 'bgr8' else a.copy()
    if m.encoding in ('rgba8', 'bgra8'):
        a = a.reshape(m.height, m.step)[:, :m.width * 4].reshape(m.height, m.width, 4)[..., :3]
        return a[..., ::-1].copy() if m.encoding == 'bgra8' else a.copy()
    raise ValueError(f'unsupported image encoding {m.encoding}')


# ------------------------------------------------------------------------------------------------ windows
def intervals_from_bool(t, v):
    """[(start, end)] where the boolean signal is on (each sample holds until the next)."""
    out, start = [], None
    for ti, vi in zip(t, v):
        if vi > .5 and start is None:
            start = ti
        elif vi <= .5 and start is not None:
            out.append((start, ti))
            start = None
    if start is not None and len(t):
        out.append((start, t[-1]))
    return out


def deadman_intervals(run):
    """Deadman-on intervals (wall s) from /tablet_gui/deadman in the bag (exact edges; procedure §6.3)."""
    b = bag(run)
    return intervals_from_bool(b['deadman_t'], b['deadman'])


def in_intervals(t, intervals):
    t = np.asarray(t, float)
    m = np.zeros(t.shape, bool)
    for a, b in intervals:
        m |= (t >= a) & (t <= b)
    return m


def commanded(run, c=None):
    """Per CBF update: commands enabled, sent inside a deadman-on interval (at twin_time + delay), no grip-missing fault,
    and a non-zero final command (procedure §6.1 'commanded update')."""
    c = c if c is not None else cbf(run)
    dm = in_intervals(c['t'] + delay_sec(run), deadman_intervals(run))
    nonzero = np.nan_to_num(np.linalg.norm(c['final'], axis=2)).max(axis=1) > 0
    return c['enabled'] & dm & ~c['missing'] & nonzero


def window_on(run, c=None):
    """Per CBF update: commands enabled and deadman on (including grip-missing and zero-command updates): the denominator
    for shares of commanded time such as M17."""
    c = c if c is not None else cbf(run)
    return c['enabled'] & in_intervals(c['t'] + delay_sec(run), deadman_intervals(run))


# ------------------------------------------------------------------------------------------------ filters
def resample(t, x, rate=30., t0=None, t1=None, max_gap=.25):
    """Linear resampling of x (N, ...) at `rate` Hz; NaN where the nearest sample is farther than max_gap."""
    t, x = np.asarray(t, float), np.asarray(x, float)
    ok = np.isfinite(x.reshape(len(x), -1)).all(axis=1)
    t, x = t[ok], x[ok]
    t0 = t[0] if t0 is None else t0
    t1 = t[-1] if t1 is None else t1
    grid = np.arange(t0, t1, 1 / rate)
    if len(t) < 2:
        return grid, np.full((len(grid),) + x.shape[1:], np.nan)
    flat = x.reshape(len(x), -1)
    out = np.stack([np.interp(grid, t, flat[:, j]) for j in range(flat.shape[1])], -1)
    i = np.clip(np.searchsorted(t, grid), 1, len(t) - 1)
    near = np.minimum(np.abs(grid - t[i - 1]), np.abs(t[i] - grid))
    out[near > max_gap] = np.nan
    return grid, out.reshape((len(grid),) + x.shape[1:])


def median_filter(x, width):
    """Running median along axis 0 (odd width), NaN-aware."""
    from numpy.lib.stride_tricks import sliding_window_view
    half = width // 2
    pad = np.concatenate([np.repeat(x[:1], half, 0), x, np.repeat(x[-1:], half, 0)])
    win = sliding_window_view(pad, width, axis=0)
    with np.errstate(all='ignore'):
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)
            return np.nanmedian(win, axis=-1)


def drop_jumps(t, x, v_jump, reanchor_sec=.3):
    """NaN out samples whose speed from the last kept sample exceeds v_jump (glove jumps). x (N, 3). If samples keep
    being rejected for longer than reanchor_sec, the new position is accepted (the hand did move, or the anchor was
    itself a jump)."""
    x = np.array(x, float)
    last, first_reject = None, None
    for i in range(len(x)):
        if not np.isfinite(x[i]).all():
            continue
        if last is not None and np.linalg.norm(x[i] - x[last]) > v_jump * max(t[i] - t[last], 1e-3):
            first_reject = t[i] if first_reject is None else first_reject
            if t[i] - first_reject <= reanchor_sec:
                x[i] = np.nan
                continue
        last, first_reject = i, None
    return x


# ------------------------------------------------------------------------------------------------ overhead camera
def _quat_matrix(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _chain_to_world(tf, frame):
    while frame != 'world':
        if frame not in tf:
            return False
        frame = tf[frame][0]
    return True


def preview_camera(run):
    """Overhead preview camera (cached): K (3, 3), D (8 rational polynomial), and world -> camera (R, t) composed from
    the bag's /tf_static (world -> nuc/camera_base -> nuc/depth_camera_link -> nuc/rgb_camera_link, an optical frame)."""
    cache = cache_dir(run) / 'preview_camera.npz'
    if cache.exists():
        d = np.load(cache)
        return d['K'], d['D'], d['R'], d['t'], (int(d['size'][0]), int(d['size'][1]))
    tf, info = {}, None
    for topic, m, ts in bag_reader(run, ('/tf_static', '/nuc/preview/rgb/camera_info')):
        if topic == '/tf_static':
            for x in m.transforms:
                q, p = x.transform.rotation, x.transform.translation
                T = np.eye(4)
                T[:3, :3], T[:3, 3] = _quat_matrix(q.x, q.y, q.z, q.w), (p.x, p.y, p.z)
                tf[x.child_frame_id] = (x.header.frame_id, T)
        elif info is None:
            info = m
        if info is not None and _chain_to_world(tf, info.header.frame_id):
            break
    frame, T = info.header.frame_id, np.eye(4)
    while frame != 'world':
        parent, Tp = tf[frame]
        T = Tp @ T
        frame = parent
    cam_to_world = T
    world_to_cam = np.linalg.inv(cam_to_world)
    K, D = np.array(info.k).reshape(3, 3), np.array(info.d, float)
    np.savez(cache, K=K, D=D, R=world_to_cam[:3, :3], t=world_to_cam[:3, 3], size=np.array([info.width, info.height]))
    return K, D, world_to_cam[:3, :3], world_to_cam[:3, 3], (info.width, info.height)


def project(run, points):
    """Pixel coordinates (N, 2) of world points in the overhead preview image (NaN behind the camera)."""
    import cv2
    K, D, R, t, _ = preview_camera(run)
    pts = np.asarray(points, float).reshape(-1, 3)
    cam = pts @ R.T + t
    rvec, _ = cv2.Rodrigues(R)
    px, _ = cv2.projectPoints(pts.reshape(-1, 1, 3), rvec, t.reshape(3, 1), K, D)
    px = px.reshape(-1, 2)
    px[cam[:, 2] <= 0] = np.nan
    return px
