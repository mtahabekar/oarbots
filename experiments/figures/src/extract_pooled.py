"""Pool every closed-loop hardware recording (48 runs, 21-22 Nov) into point / update level datasets for the figures.
`experiments/figures/run.sh extract` -> $WORK/pooled/*.npz. The recordings and caches are only read."""
import gzip
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from matplotlib.path import Path as Polygon

REPO = Path(__file__).resolve().parents[3]
sys.dont_write_bytecode = True
sys.path.insert(0, str(REPO / 'experiments/hardware/analysis'))
import catalog                       # noqa: E402
import hwdata                        # noqa: E402
import metrics                       # noqa: E402

OUT = Path(os.environ.get('WORK', '/media/taha/ExtermeLinux/claude-1000/-home-taha-ros2-colcon-ws-src-oarbots/figures_work')) / 'pooled'
STAGES = ('controller_ms', 'measure_ms', 'linearize_ms', 'predict_ms', 'rows_ms', 'qp_ms')
EX = EZ = np.arange(-.40, .7001, .005)         # cross-section histogram (m)


def footprint_distance(xy, poly):
    inside, d = Polygon(poly).contains_points(xy), np.full(len(xy), np.inf)
    for a, b in zip(poly, np.roll(poly, -1, 0)):
        ab = b - a
        t = np.clip(((xy - a) @ ab) / max(ab @ ab, 1e-12), 0, 1)
        d = np.minimum(d, np.linalg.norm(xy - a - t[:, None] * ab, axis=1))
    return np.where(inside, -d, d)


def one(rid):
    run = catalog.BY_ID[rid]
    out = dict(cbf=run.cbf, guard=run.guard, experiment=run.experiment, obstacle=run.obstacle)
    c, u, f = hwdata.cbf(run), metrics.updates(run), metrics.frames(run)
    t, delay = c['t'], hwdata.delay_sec(run)
    # ------------------------------------------------ timing
    src = hwdata.data_file(run, 'twin.cbf.jsonl.gz', required=False) or hwdata.data_file(run, 'twin.cbf.jsonl')
    rows = []
    with (gzip.open if src.suffix == '.gz' else open)(src, 'rt') as fh:
        for line in fh:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if d.get('twin_time') is not None and d.get('commands_enabled') and d.get('qp_ms') is not None:
                rows.append([d.get(k, np.nan) for k in STAGES])
    out['filter_ms'] = np.array(rows, float).reshape(-1, len(STAGES)) if run.cbf else np.zeros((0, len(STAGES)))
    s = hwdata.status_log(run)
    on = np.nan_to_num(hwdata.status_log(run, keys=('commands_enabled',))['commands_enabled']) > .5
    out['frame_p50'], out['frame_p95'] = s['frame_ms_p50'][on], s['frame_ms_p95'][on]
    tw = hwdata.twin(run)
    iv = hwdata.deadman_intervals(run)
    tt = tw['times_ns'] / 1e9
    w = hwdata.in_intervals(tt + delay, iv)
    out['twin_late_ms'] = 1e3 * (tw['received_ns'][w] / 1e9 - tt[w] - delay)
    est = np.load(hwdata.data_file(run, 'estimate.npz'))
    use = ~est['predicted'] & hwdata.in_intervals(est['measurement_ns'] / 1e9, iv)
    out['est_latency_ms'] = (est['received_ns'][use] - est['measurement_ns'][use]) / 1e6
    out['est_period_ms'] = np.diff(est['measurement_ns'][use]) / 1e6
    b = hwdata.bag(run)
    for cam in ('nuc', 'blue', 'silver'):
        m = hwdata.in_intervals(b[f'obs_{cam}_t'], iv)
        out[f'depth_age_{cam}'] = 1e3 * (b[f'obs_{cam}_v'] - b[f'obs_{cam}_t'])[m]
    a = hwdata.cache_dir(run) / 'ages.npz'
    out['hand_age_ms'] = 1e3 * np.load(a)['hands'] if a.exists() else np.zeros(0)
    # ------------------------------------------------ barrier phase portraits (rate over +-2 updates = 0.27 s)
    k = 2
    cm = u['commanded']

    def rate(x):
        r = np.full(len(x), np.nan)
        dt = t[2 * k:] - t[:-2 * k]
        r[k:-k] = np.where(dt < .40, (x[2 * k:] - x[:-2 * k]) / np.maximum(dt, 1e-3), np.nan)
        return r
    h = c['clear'] - hwdata.margin(run)
    out['clear_phase'] = np.c_[h, rate(h), u['m10'], u['m5'], np.linalg.norm(
        (c['cbf_out'] - c['nominal']).reshape(len(t), -1), axis=1), u['real_clear']][cm]
    ct, cq = hwdata.corners(run)
    q = metrics.interp_rows(ct, cq, t)
    rest, slack, rows = hwdata.rest_lengths(run), hwdata.guard_slack(run), []
    for i, pr in enumerate(hwdata.PAIRS):
        x, y = hwdata.PAIR_CORNERS[pr]
        hh = rest[pr] - slack[pr] - np.linalg.norm(q[:, x] - q[:, y], axis=1)
        rows.append(np.c_[hh, rate(hh), np.full(len(t), i)][cm])
    out['guard_phase'] = np.concatenate(rows)
    out['guard_change'] = np.c_[c['g_change'], c['g_min_slack'], u['m10']][cm]
    # ------------------------------------------------ every depth point in the obstacle's frame
    dep, o = hwdata.depth(run), hwdata.obstacle(run)['prism']
    fp, top = np.array(o['footprint'], float), float(o['top'])
    keep = np.repeat(f['window'], dep['counts'])
    P = dep['points'][keep].astype(float)
    sd, z = footprint_distance(P[:, :2], fp), P[:, 2] - top
    out['cross'] = np.histogram2d(sd, z, (EX, EZ))[0]
    out['n_points'], out['n_inside'] = len(P), int(((sd < 0) & (z < 0)).sum())
    frame_of = np.repeat(np.arange(len(dep['counts'])), dep['counts'])[keep]
    solid = np.where((sd > 0) | (z > 0), np.hypot(np.maximum(sd, 0), np.maximum(z, 0)), np.maximum(sd, z))
    near = u['m10'][np.clip(np.searchsorted(t, dep['t']), 0, len(t) - 1)]
    fr = []
    for j in np.flatnonzero(f['window']):
        x = solid[np.searchsorted(frame_of, j):np.searchsorted(frame_of, j, side='right')]
        if len(x) >= 50:
            fr.append((np.partition(x, 2)[2], f['real_clear'][j], f['inside_n'][j], near[j], f['twin_clear'][j]))
    out['frames'] = np.array(fr)
    pm = near[frame_of]
    out['n_points_free'], out['n_inside_free'] = int((~pm).sum()), int(((sd < 0) & (z < 0) & ~pm).sum())
    # lowest sheet height over the floor plan around the obstacle (2 cm cells, 8 bins of the lowest points kept as a count)
    cx, cy = fp.mean(0)
    gx = np.clip(((P[:, 0] - cx + .8) / .02).astype(int), -1, 80)
    gy = np.clip(((P[:, 1] - cy + .8) / .02).astype(int), -1, 80)
    gz = np.clip(((P[:, 2]) / .01).astype(int), 0, 149)
    ok = (gx >= 0) & (gx < 80) & (gy >= 0) & (gy < 80)
    vol = np.zeros((80, 80, 150), np.uint32)
    np.add.at(vol, (gx[ok], gy[ok], gz[ok]), 1)
    out['vol'], out['centre'], out['footprint'], out['top'] = vol, np.array([cx, cy]), fp, top
    # ------------------------------------------------ dataset counts
    out['counts'] = np.array([len(dep['counts']), dep['counts'].sum(), len(tt), len(t), int(c['enabled'].sum()), int(cm.sum()),
                              int((~est['predicted']).sum()), int(f['window'].sum())])
    return rid, out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    runs = [r.id for r in catalog.closed_loop()]
    with ProcessPoolExecutor(6) as pool:
        for rid, out in pool.map(one, runs):
            np.savez_compressed(OUT / f"{rid.replace('/', '_')}.npz", **out)
            print(rid, out['n_points'], out['n_inside'], flush=True)


if __name__ == '__main__':
    main()
