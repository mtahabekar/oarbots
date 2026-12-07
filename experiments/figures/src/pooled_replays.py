"""Point-level replays for the pooled figures (GPU, offline; the recorded data are only read).

The analyses in experiments/hardware/analysis keep one summary row per run. These repeat the same replays with the same
code paths but keep every depth residual as histograms and per material node, so all recordings can be pooled as one
dataset. `experiments/figures/run.sh replays [nudging] [calib] [grips] [landscape]`:

  nudging    A7 (experiments/hardware/analysis/a7_correction.py replay_one): free and corrected twin over the commanded
             window of the 48 closed-loop runs, scored on raw depth; here also per sheet node, and the withheld Silver camera
  calib      A4 (a4_warmup.py replay): across-day nominal vs identified (24 runs), E5 distorted / fitted / reference (25 runs)
  grips      grip_check.py: recorded vs fitted grasp offsets on the 6 fit-apply warm-ups (still hold and held-out hand motion)
  landscape  J(stretch, bending) over a grid on one simulated warm-up with known truth (R2 matched_S_r1, hands:60)

Outputs: $WORK/replays/<step>/*.npz (finished files are skipped).
"""
import os
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.dont_write_bytecode = True
for p in ('experiments/hardware/analysis', 'src/fabric_twin', 'scripts/hw'):
    sys.path.insert(0, str(REPO / p))
import catalog                                                              # noqa: E402
import hwdata                                                               # noqa: E402
from scipy.spatial import cKDTree                                           # noqa: E402

WORK = Path(os.environ.get('WORK', '/media/taha/ExtermeLinux/claude-1000/-home-taha-ros2-colcon-ws-src-oarbots/figures_work')) / 'replays'
SHARD, SHARDS = (int(x) for x in os.environ.get('SHARD', '0/1').split('/'))
EDGES = np.arange(-.150, .1501, .001)                                       # residual histogram (m), gate 0.15 m
POINTS = 256


def signed(q, grid, points, gate=.15):
    """fabric_twin.identify.signed_residuals, also returning the grid index of each point's nearest particle."""
    surface = q[grid]
    normal = np.cross(np.gradient(surface, axis=1), np.gradient(surface, axis=0))
    normal /= np.maximum(np.linalg.norm(normal, axis=2, keepdims=True), 1e-12)
    flat, normals = surface.reshape(-1, 3), normal.reshape(-1, 3)
    if normals[:, 2].mean() < 0:
        normals = -normals
    distance, index = cKDTree(flat).query(points)
    r = np.einsum('ij,ij->i', points - flat[index], normals[index])
    return np.where(distance <= gate, r, np.nan), index


class Acc:
    """Histogram of residuals and per-node sums (count, r, |r|, (rho tanh(r/rho))^2 with rho = 50 mm)."""

    def __init__(self, nodes):
        self.hist, self.node, self.total = np.zeros(len(EDGES) - 1), np.zeros((nodes, 4)), 0

    def add(self, r, index):
        ok = np.isfinite(r)
        self.total += len(r)
        r, index = r[ok], index[ok]
        self.hist += np.histogram(r, EDGES)[0]
        for c, v in enumerate((np.ones_like(r), r, np.abs(r), (.05 * np.tanh(r / .05)) ** 2)):
            np.add.at(self.node[:, c], index, v)

    def out(self, name):
        return {f'{name}_hist': self.hist, f'{name}_node': self.node, f'{name}_total': self.total}


def nudging(run):
    out_path = WORK / 'nudging' / f'{run.day}_{run.name}.npz'
    if out_path.exists():
        return
    import a1_contact
    from fabric_twin.cloth import TwinCloth
    from fabric_twin.feedback import Nudger
    from fabric_twin.node import load_twin_config
    from prediction_eval import obstacle_for
    t0 = time.time()
    loaded = load_twin_config(run.folder / 'cell/twin.yaml')
    spec, fb = obstacle_for(run.folder, loaded[0]), loaded[1]
    delay_ns = int(hwdata.delay_sec(run) * 1e9)
    tw = hwdata.twin(run)
    t_ns, pos, vel = tw['times_ns'], tw['positions'], tw['velocities']
    c_ns, corners = tw['corners_ns'], tw['corners'].astype(float)
    dep = np.load(hwdata.data_file(run, 'twin.depth.npz'))
    d_ns, offs, allp = dep['stamps_ns'], np.r_[0, np.cumsum(dep['counts'])], dep['points']
    est = np.load(hwdata.data_file(run, 'estimate.npz'))
    use = ~est['predicted']
    e_meas, e_recv = est['measurement_ns'][use], est['received_ns'][use]
    e_q, e_v, e_cov = (est[k][use].astype(float) for k in ('positions', 'velocities', 'covariance'))
    e_vis, e_deg = est['visibility'][use].astype(float), est['degraded'][use]
    side = int(round(np.sqrt(e_q.shape[1])))
    order = np.argsort(np.maximum(e_meas, e_recv - delay_ns), kind='stable')
    apply_at = np.maximum(e_meas, e_recv - delay_ns)[order]
    silver = a1_contact.silver_depth(run) if (run.data / 'bag/bag_0.mcap').exists() else None
    iv = hwdata.deadman_intervals(run)
    w0, w1 = int(iv[0][0] * 1e9), int(iv[-1][1] * 1e9)
    frames = np.flatnonzero((c_ns >= w0) & (c_ns <= w1))
    i0 = int(np.argmin(np.abs(t_ns - c_ns[frames[0]])))
    free, corr = TwinCloth(spec, corners[frames[0]]), TwinCloth(spec, corners[frames[0]])
    for cl in (free, corr):
        cl.targets = cl.to_twin(corners[frames[0]])
        cl.set_state(pos[i0].astype(float), vel[i0].astype(float))
        cl.set_external(np.zeros((cl.count, 3)))
    grid = np.lexsort((free.uv[:, 0], free.uv[:, 1])).reshape(spec.cells_y + 1, spec.cells_x + 1)
    nudger, history = Nudger(corr, side, side, fb), deque(maxlen=120)
    k_est, last = int(np.searchsorted(apply_at, c_ns[frames[0]], side='right')), None

    def by_frame(stamps):
        sel = np.flatnonzero((stamps >= c_ns[frames[0]]) & (stamps <= c_ns[frames[-1]]))
        j, d = np.searchsorted(c_ns, stamps[sel]), {}
        for s, k in zip(sel, j):
            if k < len(c_ns) and abs(int(c_ns[k]) - int(stamps[s])) <= 50e6:
                d.setdefault(int(k), []).append(int(s))
        return d
    dep_frames = by_frame(d_ns)
    sil_frames = by_frame((silver['t'] * 1e9).astype(np.int64)) if silver is not None and len(silver['t']) else {}
    acc = {m: Acc(grid.size) for m in ('free', 'corrected', 'free_silver', 'corrected_silver')}
    forces, field, rng = [], np.zeros((grid.size, 4)), np.random.default_rng(0)
    series = []
    for n, j in enumerate(frames):
        free.step(corners[j])
        corr.step(corners[j])
        q, v = corr.state()
        history.append((int(c_ns[j]), q, v))
        while k_est < len(order) and apply_at[k_est] <= c_ns[j]:
            e = order[k_est]
            k_est += 1
            stamp = int(e_meas[e])
            h = min(history, key=lambda x: abs(x[0] - stamp))
            if abs(h[0] - stamp) > 1.5e9 * spec.frame_dt or (last is not None and stamp <= last):
                continue
            dt = 1 / 15 if last is None else min(.5, max(1e-3, (stamp - last) / 1e9))
            last = stamp
            force, info = nudger.force(h[1], h[2], e_q[e], e_v[e], e_cov[e].reshape(-1, 6, 6), e_vis[e], dt)
            if info.get('diverged') and not e_deg[e]:
                corr.place_from_mesh(e_q[e], side, side, corr.to_world(corr.targets), e_v[e])
                nudger.reset()
                corr.set_external(np.zeros((corr.count, 3)))
                history.clear()
                continue
            corr.set_external(force)
            f = np.asarray(force)[grid.ravel()] / np.maximum(np.asarray(corr.mass)[grid.ravel()][:, None], 1e-12)
            field[:, 0] += 1
            field[:, 1:] += f
            forces.append((info['force_total_n'], info['residual_total_n'], info['error_p50_m'], info['error_p95_m'],
                           np.linalg.norm(f, axis=1).mean()))
        if j not in dep_frames and j not in sil_frames:
            continue
        qf, qc = free.state()[0], corr.state()[0]
        for source, table, tag in ((dep_frames, (allp, offs), ''),
                                   (sil_frames, (silver['points'], silver['offsets']) if sil_frames else None, '_silver')):
            for d in source.get(j, []):
                p = table[0][table[1][d]:table[1][d + 1]].astype(float)
                if len(p) < 20:
                    continue
                if len(p) > POINTS:
                    p = p[rng.choice(len(p), POINTS, replace=False)]
                row = [c_ns[j] / 1e9]
                for m, qq in (('free', qf), ('corrected', qc)):
                    r, idx = signed(qq, grid, p)
                    acc[m + tag].add(r, idx)
                    row.append(np.sqrt(np.nanmean((.05 * np.tanh(r / .05)) ** 2)) if np.isfinite(r).any() else np.nan)
                if not tag:
                    series.append(row)
    res = {}
    for m, a in acc.items():
        res.update(a.out(m))
    np.savez_compressed(out_path, forces=np.array(forces), field=field, series=np.array(series), **res)
    print(f'nudging {run.id}: {acc["free"].total} points, {time.time() - t0:.0f} s', flush=True)


def run_hypotheses(idf, spec_windows, out_path, label):
    """[(name, spec, window, names, theta, point_grips, self_collision)] -> one npz of Acc outputs."""
    res, t0 = {}, time.time()
    for name, spec, window, names, theta, point, selfc in spec_windows:
        acc = Acc((spec.cells_x + 1) * (spec.cells_y + 1))
        rec = []

        def record(q, grid, points, gate_m=.15):
            r, idx = signed(q, grid, points, gate_m)
            rec.append((r, idx))
            return r
        idf.signed_residuals = record

        class Fwd(idf.Forward):
            def _batch(self, n, insets=None):
                insets = tuple(round(float(x), 4) for x in (insets or (0., 0., 0., 0.)))
                if (insets, self.point_grips) not in self.models:
                    self.models[(insets, self.point_grips)] = idf.SheetBatch(
                        self.spec, 1, self.window.grips[0], self_collision=selfc,
                        pins_uv=idf.grip_uv(self.spec, insets) if self.point_grips else None)
                return self.models[(insets, self.point_grips)]
        f = Fwd(spec, window, names, point_grips=point)
        f.raw(np.asarray(theta, float)[None])
        for r, idx in rec:
            acc.add(r, idx)
        res.update(acc.out(name))
    np.savez_compressed(out_path, **res)
    print(f'{label}: {time.time() - t0:.0f} s', flush=True)


def calib():
    from fabric_twin import identify as idf
    from fabric_twin.node import load_twin_config
    import a4_warmup as a4
    for rid, hyps in a4.replay_jobs('all')[SHARD::SHARDS]:
        run = catalog.BY_ID[rid]
        out_path = WORK / 'calib' / f'{run.day}_{run.name}.npz'
        if out_path.exists():
            continue
        w = a4.commanded_window_ns(run)
        tw, dep = np.load(hwdata.data_file(run, 'twin.npz')), np.load(hwdata.data_file(run, 'twin.depth.npz'))
        offs, allp = np.r_[0, np.cumsum(dep['counts'])], dep['points']
        plist = [allp[x:y] for x, y in zip(offs[:-1], offs[1:])]
        cns = tw['corners_ns']
        window = idf.make_window(cns, tw['corners'], dep['stamps_ns'], plist, max(w[0], int(cns[0])),
                                 min(w[1], int(cns[-1])), 2, 128, 1.)
        run_hypotheses(idf, [(n, load_twin_config(Path(cfg))[0], window, a4.GRIP_NAMES, [off[g] for g in a4.GRIP_NAMES],
                              point, selfc) for n, cfg, point, selfc, off in hyps], out_path, f'calib {rid}')


def grips():
    import json
    import identify_replay as ir
    from fabric_twin import identify as idf
    from static_fit import _spec
    for name in catalog.FITS:
        run = catalog.BY_NAME[name]
        out_path = WORK / 'grips' / f'{name}.npz'
        if out_path.exists():
            continue
        r = json.loads((run.folder / 'fit_apply/result.json').read_text())
        names, fitted = r['grips']['names'], r['grips']['values']
        spec = _spec(run.folder / 'fit_apply/cell_before/twin.yaml', {})     # the cell the fit saw
        hyp = []
        for w in ('still:3', 'hands:60'):
            window = ir.load(run.folder, w, 1, 128, 1.)
            for tag, v in (('recorded', {n: 0. for n in names}), ('fitted', fitted)):
                hyp.append((f"{w.split(':')[0]}_{tag}", spec, window, names, [v[n] for n in names], True, False))
        run_hypotheses(idf, hyp, out_path, f'grips {name}')


def landscape(dataset='r2_matched_S_r1', n=13):
    import json
    os.environ['FIT_CAMERAS'] = '0,2'                          # as R2's fits: Blue wrist and overhead
    import identify_replay as ir
    from fabric_twin import identify as idf
    from fabric_twin.node import load_twin_config
    d = Path('/media/taha/ExtermeLinux/oarbot_simulation/logs/sim_eval/rerun_2026-11/r2') / dataset
    truth = json.loads((d / 'manifest.json').read_text())['true_scales']
    spec = load_twin_config(d / 'twin.yaml')[0]
    axis = np.linspace(-1.5, 1.5, n)                           # log10 relative to the twin's nominal
    for w in ('hands:60', 'still:3'):
        window = ir.load(d, w, 1, 128, 1.)
        f = idf.Forward(spec, window, ['stretch', 'bend'], point_grips=False)
        for i in range(SHARD, n, SHARDS):
            out_path = WORK / 'landscape' / f"{dataset}_{w.split(':')[0]}_{i:02d}.npz"
            if out_path.exists():
                continue
            J = np.full(n, np.nan)
            for k, b in enumerate(axis):
                r = f.raw(np.array([[axis[i], b]]))[0]
                J[k] = 1e3 * np.sqrt(np.nanmean((.05 * np.tanh(r / .05)) ** 2))
            np.savez(out_path, J=J, stretch=axis[i], bend=axis, truth=json.dumps(truth))
            print(f'landscape {w} {i + 1}/{n}: {np.nanmin(J):.2f} mm', flush=True)


if __name__ == '__main__':
    steps = sys.argv[1:] or ['nudging', 'grips', 'calib', 'landscape']
    for s in steps:
        (WORK / s).mkdir(parents=True, exist_ok=True)
        if s == 'nudging':
            for r in catalog.closed_loop()[SHARD::SHARDS]:
                nudging(r)
        else:
            {'calib': calib, 'grips': grips, 'landscape': landscape}[s]()
