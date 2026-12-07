#!/usr/bin/env python3
"""Shadow evaluation of the force/strain rows on the recorded hardware carries (paper_claude/v6, 30 Nov).
`fabric_run.sh paper shadow run [--runs ...] [--workers N]` (GPU), then `paper shadow report`.

Nothing here moves a robot or measures a force: every 'force' and 'strain' is the identified, visually corrected twin's.

run     Each closed-loop carry is replayed as in A7: the twin of that run's own cell follows the recorded grasps and receives the
        recorded estimates (nudging), beside a twin without nudging. At every recorded 15 Hz filter update, three controllers get the
        same twin state, recorded hand velocities, recorded nominal command and the command that was really sent last:
          logged   the hardware filter as run (7-cell predictor, clearance rows) and the separation safeguard, for checking the replay
                   against the recorded command
          clear    clearance rows with the paper's predictor (14 cells)
          load     clear + grasp-force and strain rows, with priority (limits below)
          span     clear, then the separation safeguard of the run (reserve 3.5 cm), as on hardware
        Limits: force 10 N, extension 10 %, shear cosine 0.2 ('load'); 20 N with the same strain limits ('load20'). 20 N is the
        simulation study's value and never acts at the identified stiffness; 10 N is about what a person holds comfortably (hardware test
        guide, estimate). Extension 10 % is the material study's limit for its softest sheet: the identified twin stretches several
        per cent under its own weight. Fixed before the first run.
        Once a second the fine twin is rolled out 0.33 s from the same state under the load command, with constant hand velocity, to
        score the reduced predictor; every third of these, each of the six robot velocity components is also perturbed by
        +-2 cm/s, to score the analytic sensitivities.
report  Pools all updates (48 carries): how often each limit acts and what it does to the command, how loaded the sheet is when the
        separation safeguard acts, prediction error against horizon with the persistence baseline, sensitivity direction and
        magnitude, and the effect of nudging on the modeled force.
"""
import argparse
import csv
import gzip
import json
import os
import sys
import time
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'shadow'
WORK = catalog.WORK / 'shadow'
NOBIAS = bool(os.environ.get('SHADOW_NOBIAS'))            # the load-bias observer off in every controller (run folder run_nobias, report --nobias)
INPUT = bool(os.environ.get('SHADOW_INPUT'))              # clearance predicted from the input-driven response only (run_input)
RUNDIR = 'run_nobias' if NOBIAS else 'run_input' if INPUT else 'run'
FORCE, FORCE_ALT, EXTENSION, SHEAR = 10., 20., .10, .2
ROLL_EVERY, FD_EVERY, FD = 15, 45, .02         # filter updates (15 Hz); FD in m/s


def input_driven(c):
    """Clearance rows of controller c from the current fine geometry plus the input-driven reduced response, as the force and strain
    rows already are: the free drift of the reduced mesh (its own internal forces on the restricted geometry) is dropped."""
    update, rows = c.update, c._clearance_rows

    def new_update(state, corners, leaders, dt, nominal=None):
        c._lead = np.asarray(leaders, float)
        return update(state, corners, leaders, dt, nominal)

    def new_rows(q, h_now, qc, out):
        speed = c.settings.max_speed if c.settings.max_speed > 0 else np.inf
        V = np.r_[np.clip(c.u_prev, -speed, speed).ravel(), c._lead.ravel()]
        o = dict(out)
        o['q'] = qc[None] + np.einsum('nmxc,c->nmx', out['sq'], V)
        o['v'] = np.einsum('nmxc,c->nmx', out['sv'], V)
        return rows(q, h_now, qc, o)
    c.update, c._clearance_rows = new_update, new_rows


def records(run):
    rows = []
    src = hwdata.data_file(run, 'twin.cbf.jsonl.gz', required=False) or hwdata.data_file(run, 'twin.cbf.jsonl')
    with (gzip.open if src.suffix == '.gz' else open)(src, 'rt') as f:
        for line in f:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if d.get('twin_time') is not None and d.get('nominal_velocity') is not None and d.get('follower_command') is not None:
                rows.append(d)
    return rows


def replay_one(rid):
    os.environ.setdefault('WARP_CACHE_PATH', '/tmp/oarbots-fabric-audit-gpu')
    os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
    for p in ('src/fabric_twin', 'scripts/hw'):
        sys.path.insert(0, str(catalog.REPO / p))
    from fabric_twin.cbf import TwinCbf, default_settings_path, load_settings
    from fabric_twin.cloth import TwinCloth
    from fabric_twin.feedback import Nudger
    from fabric_twin.node import load_twin_config
    from fabric_twin.stretch import StretchGuard, StretchSpec
    from prediction_eval import obstacle_for
    run = catalog.BY_ID[rid]
    out_path = WORK / RUNDIR / f"{rid.replace('/', '_')}.npz"
    if out_path.exists():
        return rid
    t_start = time.time()
    loaded = load_twin_config(run.folder / 'cell/twin.yaml')
    spec, fb = obstacle_for(run.folder, loaded[0]), loaded[1]
    cfg = hwdata.twin_cfg(run)
    delay_ns = int(hwdata.delay_sec(run) * 1e9)
    tw = hwdata.twin(run)
    t_ns, pos, vel = tw['times_ns'], tw['positions'], tw['velocities']
    c_ns, corners = tw['corners_ns'], tw['corners'].astype(float)
    est = np.load(hwdata.data_file(run, 'estimate.npz'))
    use = ~est['predicted']
    e_meas, e_recv = est['measurement_ns'][use], est['received_ns'][use]
    e_q, e_v, e_cov = (est[k][use].astype(float) for k in ('positions', 'velocities', 'covariance'))
    e_vis, e_deg = est['visibility'][use].astype(float), est['degraded'][use]
    side = int(round(np.sqrt(e_q.shape[1])))
    order = np.argsort(np.maximum(e_meas, e_recv - delay_ns), kind='stable')
    apply_at = np.maximum(e_meas, e_recv - delay_ns)[order]
    iv = hwdata.deadman_intervals(run)
    frames = np.flatnonzero((c_ns >= int(iv[0][0] * 1e9)) & (c_ns <= int(iv[-1][1] * 1e9)))
    i0 = int(np.argmin(np.abs(t_ns - c_ns[frames[0]])))
    free, corr, roll = (TwinCloth(spec, corners[frames[0]]) for _ in range(3))
    for cl in (free, corr, roll):
        cl.targets = cl.to_twin(corners[frames[0]])
        cl.set_state(pos[i0].astype(float), vel[i0].astype(float))
        cl.set_external(np.zeros((cl.count, 3)))
    nudger, history = Nudger(corr, side, side, fb), deque(maxlen=120)
    k_est, last = int(np.searchsorted(apply_at, c_ns[frames[0]], side='right')), None
    recs = records(run)
    rec_at = {}
    rt = np.array([int(round(d['twin_time'] * 1e9)) for d in recs])
    for i, j in enumerate(np.searchsorted(c_ns, rt)):
        for jj in (j - 1, j):
            if 0 <= jj < len(c_ns) and abs(int(c_ns[jj]) - int(rt[i])) < 9e6:
                rec_at[jj] = i
    hw = load_settings(default_settings_path())
    if NOBIAS:
        hw = replace(hw, observer_gain=0.)
    paper = replace(hw, prediction_grid_cells=14)
    load = replace(paper, tension_limit=FORCE, strain_enabled=True, weft_strain_limit=EXTENSION, warp_strain_limit=EXTENSION, shear_limit=SHEAR)
    opt = cfg['cbf']
    make = lambda s: TwinCbf(corr, s, int(opt['period']), float(opt['max_speed_mps']), float(opt['margin_m']))   # noqa: E731
    ctrl = dict(logged=make(hw), clear=make(paper), load=make(load), load20=make(replace(load, tension_limit=FORCE_ALT)))
    if INPUT:
        for x in ctrl.values():
            input_driven(x.controller)
    gd = cfg['stretch_guard']
    gspec = StretchSpec(edge_slack_m=float(gd['edge_slack_m']), diagonal_slack_m=float(gd['diagonal_slack_m']),
                        alpha_per_s=float(gd['alpha_per_s']), max_speed_mps=float(gd['max_speed_mps']))
    guard = StretchGuard(spec.width_m, spec.height_m, gspec, corr.grip_spans if spec.grip_insets_m else None)
    measure_ctl = ctrl['load'].controller
    strain = measure_ctl.fine_strain
    rows, preds, sens = [], [], []
    force_now = np.zeros((corr.count, 3))
    n_upd = 0
    for j in frames:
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
            force_now = np.asarray(force, float)
            corr.set_external(force_now)
        if j not in rec_at:
            continue
        d = recs[rec_at[j]]
        if not d.get('commands_enabled') or d.get('fault'):
            continue
        leader = np.array(d['leader_velocity'], float)
        # the nominal command is logged in the controller's (twin) frame; leader and final commands are in the world frame
        nominal = corr.vector_to_world(np.array(d['nominal_velocity'], float))
        sent = np.array(d['follower_command'], float)
        qt, vt = corr.state_twin()
        _, _, tension, ks = measure_ctl._measure(qt)
        m = strain.measures(qt)
        tension_free = [float(np.linalg.norm(measure_ctl.red.fine.resultant(free.state_twin()[0], p))) for p in measure_ctl.fine_patches]
        cmd, dbg, raw = {}, {}, {}
        for name, c in ctrl.items():
            cmd[name], dbg[name] = c.update(leader, nominal)
            raw[name] = c.controller.u_prev.copy()
        grips = corr.to_world(corr.targets)
        span = {n: guard.filter(grips[:2], grips[2:], leader, cmd[n])[0] for n in ('logged', 'clear')}
        rows.append(dict(t=c_ns[j] / 1e9, T=tension, T_free=tension_free, ks=ks, ext=float(m[:, :2].max()),
                         ext95=float(np.percentile(m[:, :2].max(1), 95)), shear=float(np.abs(m[:, 2]).max()),
                         clearance=float(dbg['clear']['min_clearance']), log_T=d['tension'],
                         spans=[float(np.linalg.norm(grips[b] - grips[a])) for a, b in ((0, 1), (0, 2), (1, 3), (0, 3), (1, 2))],
                         nominal=nominal, sent=sent, logged=span['logged'] if run.guard else cmd['logged'], clear=cmd['clear'],
                         span=span['clear'], load=cmd['load'], load20=cmd['load20'], leader=leader,
                         guard_raw=np.array(d['follower_velocity'], float), correction_n=float(np.linalg.norm(force_now.sum(0))),
                         status=[{'feasible': 0, 'relaxed_soft': 1, 'relaxed_hard': 2}.get(dbg[n]['status'], 3) for n in ctrl],
                         ms=dbg['load']['controller_ms']))
        if n_upd % ROLL_EVERY == 0:
            lead_t = corr.vector_to_twin(leader)
            q_w, v_w = corr.state()
            for which, nm in enumerate(('logged', 'load')):
                c = ctrl[nm].controller
                made, u = c.frame - 1, raw[nm]
                pend = [(k, kind, key, p, g) for arr in c.pending for (kind, key, k, mk, p, g, _) in c.pending[arr] if mk == made]
                if not pend:
                    continue
                eps = dbg[nm]['conformal']

                def rollout(robots):
                    """Measured outputs of the fine twin at the predictor's output times under constant grasp velocities (twin frame)."""
                    roll.targets = corr.targets.copy()
                    roll.set_state(q_w, v_w)
                    roll.set_external(force_now)
                    V, out = np.vstack((robots, lead_t)), []
                    for f in range(1, 21):
                        roll.step(roll.to_world(corr.targets + V * spec.frame_dt * f))
                        if f % 4 == 0:
                            x = roll.state_twin()[0]
                            dd, _, T, K = c._measure(x)
                            out.append((dd - c.settings.margin, T, K))
                    return out
                now = c._measure(qt)
                now = (now[0] - c.settings.margin, now[2], now[3])
                real = rollout(u)
                LIM = c.settings.tension_limit
                get = dict(clearance=lambda o, key: o[0][key], tension=lambda o, key: LIM - o[1][key], strain=lambda o, key: 1 - o[2][key])
                code = dict(clearance=0, tension=1, strain=2)
                for k, kind, key, p, g in pend:
                    preds.append((n_upd, which, code[kind], key, k, p, get[kind](real[k], key), get[kind](now, key), eps[kind][k]))
                if n_upd % FD_EVERY == 0 and (nm == 'load' or any(x[1] == 'clearance' for x in pend)):
                    grad = {}
                    for a in range(6):
                        du = np.zeros(6)
                        du[a] = FD
                        plus, minus = rollout(u + du.reshape(2, 3)), rollout(u - du.reshape(2, 3))
                        for k, kind, key, p, g in pend:
                            if k in (1, 4):
                                grad.setdefault((kind, key, k), (g[:6], np.zeros(6)))[1][a] = (get[kind](plus[k], key) - get[kind](minus[k], key)) / (2 * FD)
                    for (kind, key, k), (g, f) in grad.items():
                        sens.append((n_upd, which, code[kind], key, k, *g, *f))
        n_upd += 1
        for c in ctrl.values():
            c.applied(sent, leader)
    if not rows:
        print(f'{rid}: no updates', flush=True)
        return rid
    res = {k: np.array([r[k] for r in rows]) for k in rows[0]}
    out_path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out_path, preds=np.array(preds, float).reshape(-1, 9), sens=np.array(sens, float).reshape(-1, 17), **res)
    e = np.linalg.norm(res['logged'] - res['sent'], axis=2)
    print(f"{rid} {run.label}: {len(rows)} updates, replayed vs recorded command {100 * np.median(e):.1f} cm/s median "
          f"({100 * np.percentile(e, 95):.1f} p95), {len(preds)} predictions, {len(sens)} gradients, {time.time() - t_start:.0f} s", flush=True)
    return rid


def replay(a):
    runs = [r for r in catalog.closed_loop() if r.experiment in ('E3', 'E4') and (not a.runs or any(x in r.id for x in a.runs))]
    if a.workers <= 1:
        for r in runs:
            replay_one(r.id)
    else:
        with ProcessPoolExecutor(a.workers) as pool:
            list(pool.map(replay_one, [r.id for r in runs]))
    if not a.runs:
        write_provenance(WORK, step='shadow run', params=dict(force=FORCE, force_alt=FORCE_ALT, extension=EXTENSION, shear=SHEAR), runs=runs)


def boot(values, stat, n=2000, seed=0):
    """Cluster bootstrap over carries: values is a list (per carry) of arrays."""
    rng = np.random.default_rng(seed)
    x = [stat(np.concatenate([values[i] for i in rng.integers(0, len(values), len(values))])) for _ in range(n)]
    return [float(v) for v in np.percentile(x, [2.5, 97.5])]


def report(a):
    OUT.mkdir(parents=True, exist_ok=True)
    D = {}
    for r in catalog.closed_loop():
        p = WORK / RUNDIR / f"{r.id.replace('/', '_')}.npz"
        if p.exists():
            D[r.id] = (r, dict(np.load(p)))
    print(len(D), 'carries')
    rest = np.array([.84, .84, .84, .84 * 2 ** .5, .84 * 2 ** .5])
    out = dict(carries=len(D), limits=dict(force_n=FORCE, force_alt_n=FORCE_ALT, extension=EXTENSION, shear=SHEAR))
    ch = lambda d, x, y: 100 * np.linalg.norm(d[x] - d[y], axis=2).max(1)                               # noqa: E731  cm/s, larger robot
    out['replay_check'] = dict(
        median_cm_s=float(np.median(np.concatenate([100 * np.linalg.norm(d['logged'] - d['sent'], axis=2).max(1) for _, d in D.values()]))),
        p95_cm_s=float(np.percentile(np.concatenate([100 * np.linalg.norm(d['logged'] - d['sent'], axis=2).max(1) for _, d in D.values()]), 95)),
        sent_speed_median_cm_s=float(np.median(np.concatenate([100 * np.linalg.norm(d['sent'], axis=2).max(1) for _, d in D.values()]))),
        force_replay_minus_live_n=float(np.median(np.concatenate([np.abs(d['T'] - d['log_T']).max(1) for _, d in D.values()]))))
    sets = dict(all=lambda r: True, safeguard_on=lambda r: r.guard, overpull_off=lambda r: not r.guard,
                filter_on=lambda r: r.cbf and r.guard)
    for name, sel in sets.items():
        ds = [d for r, d in D.values() if sel(r)]
        if not ds:
            continue
        cat = lambda f: [f(d) for d in ds]                                                               # noqa: E731
        T = cat(lambda d: d['T'][:, :2].max(1))
        s = dict(updates=int(sum(len(x) for x in T)))
        conc = np.concatenate(T)
        s['robot_force_n'] = dict(p50=float(np.median(conc)), p95=float(np.percentile(conc, 95)), p99=float(np.percentile(conc, 99)), max=float(conc.max()))
        ext = np.concatenate(cat(lambda d: 100 * d['ext']))
        s['extension_pct'] = dict(p50=float(np.median(ext)), p95=float(np.percentile(ext, 95)), max=float(ext.max()))
        for k, (x, y) in dict(separation=('span', 'clear'), force_strain=('load', 'clear'), force_strain_20N=('load20', 'clear')).items():
            c = cat(lambda d: ch(d, x, y))
            cc = np.concatenate(c)
            s[f'{k}_acts_share'] = float((cc > 1).mean())
            s[f'{k}_acts_ci'] = boot(c, lambda z: (z > 1).mean())
            s[f'{k}_mean_change_cm_s'] = float(cc.mean())
        over = [(d['T'][:, :2].max(1) > FORCE) | (100 * d['ext'] > 100 * EXTENSION) for d in ds]
        s['over_limit_share'] = float(np.concatenate(over).mean())
        slack = [(rest - d['spans']).min(1) for d in ds]
        s['beyond_reserve_share'] = float(np.mean(np.concatenate(slack) < .035))
        # what the sheet carries when the separation safeguard acts and when it does not
        act = np.concatenate(cat(lambda d: ch(d, 'span', 'clear') > 1))
        s['force_when_separation_acts_n'] = dict(p50=float(np.median(conc[act])), p95=float(np.percentile(conc[act], 95))) if act.any() else None
        lact = np.concatenate(cat(lambda d: ch(d, 'load', 'clear') > 1))
        s['separation_acts_but_not_force_strain'] = float((act & ~lact).mean())
        s['force_strain_acts_but_not_separation'] = float((lact & ~act).mean())
        s['both_act'] = float((act & lact).mean())
        # loads over the limit while every grasp pair is inside its reserve: unseen by the separation limit
        ov, sl = np.concatenate(over), np.concatenate(slack)
        s['over_limit_inside_reserve_share_of_over'] = float((sl[ov] >= .035).mean()) if ov.any() else None
        s['over_limit_inside_rest_share_of_over'] = float((sl[ov] >= 0).mean()) if ov.any() else None
        dT = np.concatenate([np.abs(d['T'][:, :2] - d['T_free'][:, :2]).max(1) for d in ds])
        s['nudging_force_effect_n'] = dict(p50=float(np.median(dT)), p95=float(np.percentile(dT, 95)))
        s['nudging_signed_effect_n'] = float(np.median(np.concatenate([d['T'][:, :2].max(1) - d['T_free'][:, :2].max(1) for d in ds])))
        s['net_correction_n'] = dict(p50=float(np.median(np.concatenate([d['correction_n'] for d in ds]))),
                                     p95=float(np.percentile(np.concatenate([d['correction_n'] for d in ds]), 95)))
        s['relaxed_share_load'] = float(np.mean(np.concatenate([d['status'][:, 2] for d in ds]) > 0))
        s['filter_ms'] = dict(p50=float(np.median(np.concatenate([d['ms'] for d in ds]))), p95=float(np.percentile(np.concatenate([d['ms'] for d in ds]), 95)))
        out[name] = s
    # predictor: which = 0 the filter that ran on hardware (7 cells, clearance rows), 1 the paper's full filter (14 cells)
    P = np.concatenate([d['preds'] for _, d in D.values()])
    S = np.concatenate([d['sens'] for _, d in D.values()])
    for which, label in enumerate(('hardware_filter', 'full_filter')):
        pred, se = {}, {}
        for kind, nm, scale in ((0, 'clearance_cm', 100.), (1, 'force_n', 1.), (2, 'ks_over_limit', 1.)):
            x = P[(P[:, 1] == which) & (P[:, 2] == kind)]
            for k in range(5):
                y = x[x[:, 4] == k]
                if len(y) < 20:
                    continue
                e, e0 = scale * (y[:, 5] - y[:, 6]), scale * (y[:, 7] - y[:, 6])
                pred.setdefault(nm, []).append(dict(
                    horizon_s=(k + 1) / 15, n=len(y), median_abs=float(np.median(np.abs(e))), p95_abs=float(np.percentile(np.abs(e), 95)), bias=float(np.median(e)),
                    persistence_median_abs=float(np.median(np.abs(e0))), persistence_p95_abs=float(np.percentile(np.abs(e0), 95)),
                    allowance_median=float(scale * np.median(y[:, 8])), covered=float(np.mean(y[:, 6] >= y[:, 5] - y[:, 8] - 1e-9))))
        for kind, nm in ((0, 'clearance'), (1, 'force'), (2, 'strain')):
            for k in (1, 4):
                x = S[(S[:, 1] == which) & (S[:, 2] == kind) & (S[:, 4] == k)]
                if len(x) < 20:
                    continue
                g, f = x[:, 5:11], x[:, 11:17]
                ng, nf = np.linalg.norm(g, axis=1), np.linalg.norm(f, axis=1)
                big = nf > np.percentile(nf, 25)                     # a gradient near zero has no direction
                cos = (g * f).sum(1) / np.maximum(ng * nf, 1e-12)
                r = (ng / np.maximum(nf, 1e-12))[big]
                se[f'{nm}_{(k + 1) / 15:.2f}s'] = dict(n=int(big.sum()), cosine_p50=float(np.median(cos[big])), cosine_p10=float(np.percentile(cos[big], 10)),
                                                       positive=float((cos[big] > 0).mean()), ratio_p50=float(np.median(r)),
                                                       ratio_p10=float(np.percentile(r, 10)), ratio_p90=float(np.percentile(r, 90)))
        out[label] = dict(prediction=pred, sensitivity=se)
    (OUT / ('shadow_nobias.json' if NOBIAS else 'shadow_input.json' if INPUT else 'shadow.json')).write_text(json.dumps(out, indent=1) + '\n')
    write_provenance(OUT, step='shadow report', params=dict(force=FORCE, extension=EXTENSION), runs=[r for r, _ in D.values()])
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('step', choices=('run', 'report'))
    p.add_argument('--runs', nargs='*')
    p.add_argument('--workers', type=int, default=1)
    args = p.parse_args()
    (replay if args.step == 'run' else report)(args)
