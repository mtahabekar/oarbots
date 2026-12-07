#!/usr/bin/env python3
"""Paper 1, H3: the reduced predictor and its sensitivities on recorded hardware states (paper1/PLAN.md, 4 Dec 2026).
`fabric_run.sh paper p1pred run [--runs ..] [--workers N]` (GPU), then `paper p1pred report`.

States: 30 per carry, evenly spaced in the longest commanded window (2 s kept clear of its ends), of the 23 E3/E4 carries (the
reference identified cell): the recorded live twin state, the recorded robot command (after filter and limits, as sent) and the
measured hand velocities, held over the 0.33 s horizon, all in the twin frame.

Reference 1, model reduction: the fine twin rolled out 0.33 s from that state under those grasp velocities (outputs every 67 ms).
Reference 2, the real sheet: the real clearance from the overhead camera's depth (third-closest point to the obstacle reference
surface) at its frame nearest t + tau (<= 50 ms), and its change since t (one camera, so the change is not a change of viewpoint).

Predictors of the clearance of a fixed particle set (the 40 particles closest to the obstacle now, closer than 25 cm, so nothing is
selected by the prediction): the reduced model on 7 cells (as run on hardware), 14 cells and all 841 particles, each as its free
motion (q(t) - q(0), lifted: how the hardware filter predicted clearance) and input-driven (S_q V, lifted: how force and strain
are predicted, and the Paper 1 predictor); persistence. Errors per particle and for the set's minimum.

Sensitivities: for the particle of the set closest to the obstacle, d clearance / d robot velocity (6) from the analytic
recursion (n' W S_q,R) against central finite differences of the fine twin (+-2 cm/s on each robot component): cosine and relative
magnitude error ||g_a - g_fd|| / ||g_fd||, at 0.2 and 0.33 s.

Runtime on this laptop: linearize + predict with the 12 sensitivity columns (analytic), the same prediction without sensitivity
columns times 13 (central finite differences on the reduced model), and 13 fine-twin rollouts (finite differences on the twin).
"""
import argparse
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'p1pred'
WORK = catalog.WORK / 'p1pred'
STATES, FD, NEAR_N, NEAR_D = 30, .02, 40, .25
PREDICTORS = ('c7', 'c14', 'full')


def predict_state_only(hz, q0, v0, corner_start, corner_velocity, frames, bias=None):
    """HorizonModel.predict (affine mode) without the 12 sensitivity columns: what one finite-difference rollout costs."""
    q = np.asarray(q0, float).copy()
    vf, qf = np.asarray(v0, float)[hz.free].ravel(), q[hz.free].ravel()
    gravity = np.tile(hz.m.gravity, len(hz.free)) * hz.mass_free
    bias = np.zeros(len(hz.free_dofs)) if bias is None else bias
    qf_lin, p_lin = hz.q_lin[hz.free].ravel(), hz.q_lin[hz.pin_nodes].ravel()
    out = []
    for step in range(1, frames * hz.substeps + 1):
        t = step * hz.h
        q[hz.pin_nodes] = hz.pins(corner_start, corner_velocity, t)
        force = hz.f_lin - hz.k_ff @ (qf - qf_lin) - hz.k_fp @ (q[hz.pin_nodes].ravel() - p_lin) + gravity + bias
        vf = hz.solve(hz.mass_free * vf + hz.h * force)
        qf = qf + hz.h * vf
        vf = hz.damping * vf
        if step % hz.substeps == 0:
            q[hz.free] = qf.reshape(-1, 3)
            out.append(q.copy())
    return out


def carry(rid):
    os.environ.setdefault('WARP_CACHE_PATH', '/tmp/oarbots-fabric-audit-gpu')
    os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
    for p in ('src/fabric_twin', 'scripts/hw'):
        sys.path.insert(0, str(catalog.REPO / p))
    from fabric_twin.cbf import TwinCbf, default_settings_path, load_settings
    from fabric_twin.cloth import TwinCloth
    from fabric_twin.node import load_twin_config
    from prediction_eval import obstacle_for
    run = catalog.BY_ID[rid]
    path = WORK / 'run' / f"{rid.replace('/', '_')}.json"
    if path.exists():
        return rid
    t_start = time.time()
    spec = obstacle_for(run.folder, load_twin_config(run.folder / 'cell/twin.yaml')[0])
    tw, opt = hwdata.twin(run), hwdata.twin_cfg(run)['cbf']
    t, c = tw['times_ns'] / 1e9, hwdata.cbf(run)
    ct, cq = hwdata.corners(run)
    iv = hwdata.deadman_intervals(run)
    a, b = max(iv, key=lambda x: x[1] - x[0])
    cl = TwinCloth(spec, cq[np.searchsorted(ct, a)])
    hw = load_settings(default_settings_path())
    make = lambda s: TwinCbf(cl, s, int(opt['period']), float(opt['max_speed_mps']), float(opt['margin_m'])).controller   # noqa: E731
    C = dict(c7=make(replace(hw, observer_gain=0.)), c14=make(replace(hw, prediction_grid_cells=14, observer_gain=0.)),
             full=make(replace(hw, prediction_grid_cells=0, observer_gain=0.)))
    cap, rad = C['c14'].capsule, C['c14'].particle_radius
    capsule_world = (hwdata.obstacle(run) or {}).get('capsule')
    dep = np.load(hwdata.data_file(run, 'twin.depth.npz'))
    d_t, offs, allp = dep['stamps_ns'] / 1e9, np.r_[0, np.cumsum(dep['counts'])], dep['points']
    overhead = np.flatnonzero(dep['camera'] == 1)          # one camera, so a change is not a change of viewpoint

    def real_at(tt):
        k = overhead[int(np.argmin(np.abs(d_t[overhead] - tt)))] if len(overhead) else 0
        if abs(d_t[k] - tt) > .05 or capsule_world is None:
            return np.nan
        p = allp[offs[k]:offs[k + 1]].astype(float)
        return float(np.sort(hwdata.capsule_distance(p, capsule_world))[2]) if len(p) >= 50 else np.nan
    delay = hwdata.delay_sec(run)
    out = []
    for tt in np.linspace(a + 2, b - 2, STATES):
        i = int(np.argmin(np.abs(t - tt)))
        k = int(np.argmin(np.abs(c['t'] + delay - tt)))
        g = cq[int(np.argmin(np.abs(ct - t[i])))]
        cl.targets = cl.to_twin(g)
        cl.set_external(np.zeros((cl.count, 3)))
        V = np.vstack((cl.vector_to_twin(np.nan_to_num(c['final'][k])), cl.vector_to_twin(np.nan_to_num(c['leader'][k]))))
        q_w, v_w = tw['positions'][i].astype(float), tw['velocities'][i].astype(float)

        def roll(vel):
            cl.targets = cl.to_twin(g)
            cl.set_state(q_w, v_w)
            res = []
            for f in range(1, 21):
                cl.step(cl.to_world(cl.to_twin(g) + vel * f / 60.))
                if f % 4 == 0:
                    res.append(cl.state_twin()[0])
            return res
        s0 = time.perf_counter()
        real = roll(V)
        ms_roll = 1e3 * (time.perf_counter() - s0)
        cl.targets = cl.to_twin(g)
        cl.set_state(q_w, v_w)
        q, vv = cl.state_twin()
        d0 = cap.distances(q, rad)[0]
        near = np.argsort(d0)[:NEAR_N]
        near = near[d0[near] < NEAR_D]
        row = dict(t=float(t[i]), near=int(len(near)), ms_fine_rollout=ms_roll)
        if not len(near):
            out.append(row)
            continue
        dref = np.array([cap.distances(x[near], rad)[0] for x in real])                    # (5, n)
        closest = int(np.argmin(d0[near]))
        # finite differences of the fine twin for the closest particle of the set
        fd = np.zeros((5, 6))
        s0 = time.perf_counter()
        for a_ in range(6):
            du = np.zeros((4, 3))
            du.ravel()[a_] = FD
            plus, minus = roll(V + du), roll(V - du)
            for n in range(5):
                fd[n, a_] = (cap.distances(plus[n][near[closest]][None], rad)[0][0] - cap.distances(minus[n][near[closest]][None], rad)[0][0]) / (2 * FD)
        row['ms_fine_fd'] = 1e3 * (time.perf_counter() - s0) + ms_roll
        row['real_now'] = real_at(float(t[i]))
        row['real_future'] = [real_at(float(t[i]) + (n + 1) / 15) for n in range(5)]
        row['fine_min'] = [float(x.min()) for x in dref]
        row['now_min'] = float(d0[near].min())
        row['pred'] = {}
        for nm, ctl in C.items():
            red, hz = ctl.red, ctl.red.horizon
            s0 = time.perf_counter()
            qc, vc = red.restrict(q), red.restrict(vv)
            hz.linearize(qc)
            o = hz.predict(qc, vc, q[cl.corner_particles], V, ctl.outputs, None)
            ms_an = 1e3 * (time.perf_counter() - s0)
            s0 = time.perf_counter()
            for _ in range(13):
                predict_state_only(hz, qc, vc, q[cl.corner_particles], V, ctl.outputs)
            ms_fd = 1e3 * (time.perf_counter() - s0)
            w = red.lift[near]
            mot = np.stack([w @ (o['q'][n] - qc) for n in range(ctl.outputs)])
            sens = np.stack([(w @ o['sq'][n].reshape(len(qc), -1)).reshape(len(near), 3, 12) for n in range(ctl.outputs)])
            inp = sens @ V.ravel()
            d_free = np.array([cap.distances(q[near] + mot[n], rad)[0] for n in range(5)])
            d_inp = np.array([cap.distances(q[near] + inp[n], rad)[0] for n in range(5)])
            grads = []
            for n in range(5):
                x = q[near[closest]] + inp[n][closest]
                _, nrm, _ = cap.distances(x[None], rad)
                grads.append((nrm[0] @ sens[n][closest])[:6].tolist())
            row['pred'][nm] = dict(ms_analytic=ms_an, ms_reduced_fd=ms_fd,
                                   free=(d_free - dref).tolist(), inp=(d_inp - dref).tolist(),
                                   free_min=[float(x.min()) for x in d_free], inp_min=[float(x.min()) for x in d_inp], grad=grads)
        row['persist'] = (d0[near][None] - dref).tolist()
        row['fd'] = fd.tolist()
        out.append(row)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(dict(run=rid, label=run.label, states=out)))
    print(f"{rid} {run.label}: {len(out)} states ({time.time() - t_start:.0f} s)", flush=True)
    return rid


def runs_used():
    return [r for r in catalog.closed_loop() if r.experiment in ('E3', 'E4')]


def run(a):
    (WORK / 'run').mkdir(parents=True, exist_ok=True)
    runs = [r for r in runs_used() if not a.runs or any(x in r.id for x in a.runs)]
    if a.workers <= 1:
        for r in runs:
            carry(r.id)
    else:
        with ProcessPoolExecutor(a.workers) as pool:
            list(pool.map(carry, [r.id for r in runs]))
    if not a.runs:
        write_provenance(WORK / 'run', step='p1pred run', params=dict(states=STATES, fd=FD, near_n=NEAR_N, near_d=NEAR_D), runs=runs)


def report(_a):
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    for r in runs_used():
        p = WORK / 'run' / f"{r.id.replace('/', '_')}.json"
        if p.exists():
            rows.append(json.loads(p.read_text()))
    rng = np.random.default_rng(0)
    horizon = [round((n + 1) / 15, 3) for n in range(5)]
    out = dict(carries=len(rows), states=sum(len([s for s in r['states'] if 'pred' in s]) for r in rows), horizon_s=horizon)

    def per_carry(fn):
        return [np.asarray([fn(s) for s in r['states'] if 'pred' in s], float) for r in rows]

    def summ(per, absval=True):
        x = np.concatenate(per)
        b = [np.median(np.abs(y) if absval else y) for y in (np.concatenate([per[i] for i in rng.integers(0, len(per), len(per))]) for _ in range(1000))]
        return dict(median=float(np.median(np.abs(x) if absval else x)), ci=[float(v) for v in np.percentile(b, [2.5, 97.5])],
                    p95=float(np.percentile(np.abs(x), 95)), bias=float(np.median(x)))
    # 1. model reduction error, all particles of the fixed set, per horizon (cm)
    for n in range(5):
        for nm in PREDICTORS:
            for mode in ('free', 'inp'):
                out.setdefault('reduction', {}).setdefault(f'{nm}_{mode}', []).append(
                    summ([100 * np.concatenate([np.asarray(s['pred'][nm][mode][n]) for s in r['states'] if 'pred' in s] or [np.empty(0)]) for r in rows]))
        out.setdefault('reduction', {}).setdefault('persistence', []).append(
            summ([100 * np.concatenate([np.asarray(s['persist'][n]) for s in r['states'] if 'pred' in s] or [np.empty(0)]) for r in rows]))
    # 2. against the real sheet: predicted change of the minimum clearance vs the real change (cm)
    for n in range(5):
        def real_change(s, n=n):
            return s['real_future'][n] - s['real_now']
        for nm in PREDICTORS:
            for mode in ('free', 'inp'):
                key = f'{nm}_{mode}'
                per = per_carry(lambda s, nm=nm, mode=mode, n=n: 100 * ((s['pred'][nm][f'{mode}_min'][n] - s['now_min']) - real_change(s)))
                out.setdefault('real_change', {}).setdefault(key, []).append(summ([p[np.isfinite(p)] for p in per]))
        for key, fn in (('fine_twin', lambda s, n=n: 100 * ((s['fine_min'][n] - s['now_min']) - real_change(s))),
                        ('persistence', lambda s, n=n: 100 * (0. - real_change(s)))):
            per = per_carry(fn)
            out.setdefault('real_change', {}).setdefault(key, []).append(summ([p[np.isfinite(p)] for p in per]))
    # 3. sensitivities against fine finite differences (closest particle), 0.2 s and 0.33 s
    for n in (2, 4):
        for nm in PREDICTORS:
            cos, rel = [], []
            for r in rows:
                for s in r['states']:
                    if 'pred' not in s:
                        continue
                    ga, gf = np.asarray(s['pred'][nm]['grad'][n]), np.asarray(s['fd'][n])
                    if np.linalg.norm(gf) < 1e-3:
                        continue
                    cos.append(ga @ gf / max(np.linalg.norm(ga) * np.linalg.norm(gf), 1e-12))
                    rel.append(np.linalg.norm(ga - gf) / np.linalg.norm(gf))
            cos, rel = np.array(cos), np.array(rel)
            out.setdefault('sensitivity', {}).setdefault(nm, {})[str(horizon[n])] = dict(
                states=int(len(cos)), cosine_median=float(np.median(cos)), cosine_p25=float(np.percentile(cos, 25)),
                positive=float(np.mean(cos > 0)), rel_error_median=float(np.median(rel)), rel_error_p75=float(np.percentile(rel, 75)))
    # 4. runtime (ms, median over states)
    st = [s for r in rows for s in r['states'] if 'pred' in s]
    out['runtime_ms'] = {nm: dict(analytic=float(np.median([s['pred'][nm]['ms_analytic'] for s in st])),
                                  reduced_fd=float(np.median([s['pred'][nm]['ms_reduced_fd'] for s in st]))) for nm in PREDICTORS}
    out['runtime_ms']['fine_fd'] = float(np.median([s['ms_fine_fd'] for s in st]))
    out['runtime_ms']['fine_rollout'] = float(np.median([s['ms_fine_rollout'] for s in st]))
    (OUT / 'summary.json').write_text(json.dumps(out, indent=1) + '\n')
    write_provenance(OUT, step='p1pred report', params=dict(states=STATES, fd=FD), runs=[catalog.BY_ID[r['run']] for r in rows])
    for k in ('reduction', 'real_change'):
        for nm, v in out[k].items():
            print(f"{k:12s} {nm:12s} " + '  '.join(f"{x['median']:5.2f} ({x['bias']:+5.2f})" for x in v))
    print(json.dumps(out['sensitivity'], indent=1))
    print(json.dumps(out['runtime_ms'], indent=1))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('step', choices=('run', 'report'))
    p.add_argument('--runs', nargs='*')
    p.add_argument('--workers', type=int, default=1)
    a = p.parse_args()
    (run if a.step == 'run' else report)(a)
