#!/usr/bin/env python3
"""Recorded hand motions, simulated sheet and robots (paper_claude/v6, 30 Nov).
`fabric_run.sh paper closed run [--runs ..] [--workers N] [--variants ..]` (GPU), then `paper closed report`.

Answers 'what would have happened on the recorded carries with force and strain rows instead of the grasp-separation safeguard'.
The person does not react: the hands follow their recorded trajectory whatever the robots do. The sheet is the carry's own
identified twin (no nudging, no estimation error), the robots obey the arm response identified from the logs (a11: 50 ms dead
time, 100 ms lag, delivery 0.93) and the same workspace wall and 0.15 m/s cap as the bridge. Each carry starts from its recorded
twin state. Forces are the simulated sheet's.

  hands     fused glove positions (bag), jumps dropped and median-filtered as in A6, then a 0.15 s moving average. They are not pulled
            into the sheet's reach, so a hand can over-pull the sheet, as on the real one. The controller sees the hand position of
            0.137 s ago (the measured hand age) carried to now with the velocity of that time, as the node does.
  nominal   the hardware follower: hand velocity (<= 0.5 m/s) + 2 /s x formation error, formation set at the window's start
  filter    the paper's predictor (14 cells), 15 Hz, margin and limits as in shadow_filters
  variants  as_run    the run's own configuration (7-cell clearance rows if the filter was on; separation safeguard if it was on), for
                      checking the simulation against the recorded robot motion
            none      nominal only
            span      nominal + separation safeguard (filter off)
            clear     clearance rows
            clear_span  clearance rows, then the separation safeguard (the hardware form)
            load      clearance + force (10 N) + extension (10 %) rows with priority
            load20     the same with the simulation study's 20 N
            Pilot (21 Nov live_164441, 30 Nov): with load the rows are relaxed in 22 % of the updates although the force stays below 5 N,
            because the reduced model overpredicts the force response of the slack sheet (about x4 at 0.33 s, shadow) and the arms'
            0.4 m/s2 cannot undo it. Turning the bias observer off and scoring predictions with measured instead of commanded robot
            velocity did not change that and was dropped. The carries with the reference parameters (E3, E4: 23) are used; the E5
            carries ran deliberately distorted twins.
            clear_span_nb  clear_span without the load-bias observer (added 30 Nov after the shadow showed its saturation)
            clear_span_in  clear_span with clearance predicted from the input-driven response only (added 30 Nov: the shadow shows that
                      the hardware predictor's error is a drift offset, see shadow_filters.input_driven)
  walls     each variant with the workspace limits (as on hardware) and without them ('_free')
"""
import argparse
import json
import os
import re
import sys
import time
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import numpy as np

sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from provenance import write_provenance  # noqa: E402
from shadow_filters import EXTENSION, FORCE, FORCE_ALT, SHEAR, input_driven  # noqa: E402

OUT = catalog.RESULTS / 'closed'
WORK = catalog.WORK / 'closed'
DEAD, LAG, DELIVERY = .05, .10, .93
HAND_DELAY = .137
# Further names force_cNN_tMM / load_cNN_tMM: clearance input-driven, force (and strain 10 %, load_) rows, reduced mesh of NN cells (0: full), filter
# limit MM N (the assessment stays 10 N). Chosen on the five pilot carries only, then confirmed on the other 18.
# Stiffness (30 Nov, written before the runs). A name ending in @sK multiplies the sheet's stretch (warp, weft, shear) of the simulated sheet AND of the filter's model by K
# (0.3 and 3; the recorded hand motions, the force limit of 10 N, the strain limit and every gain stay). The claim tested is the user's: the same
# physical limit carries over to sheets of other stiffness. Criteria, fixed before the runs, judged on the 18 carries outside the pilot:
#   at every K, the share of samples with a robot-grasp force over 10 N is at most 1 %, and the share inside the reference surface is at most
#   1 percentage point above clear_span at the same K. Nothing requires the filter to beat the separation limit in force or stretch.
# The chosen filter is load_c20_t10 (pilot: 43-50 ms, fits the 15 Hz period; picked on the five pilot carries).
# Variants added for v7 (30 Nov), fixed before the first run. full = the linear implicit predictor on all 841 twin particles instead of 14 cells
# (pilot_force_predictor: force error 0.38 against 4.7 N), clearance input-driven. Rule for 'the force rows work', fixed before the runs, judged on the 18
# carries outside the pilot (live_164441, 171907, 181815, 185038, 190001): share of samples with a robot grasp over 10 N and share inside the
# reference surface both not larger than with clear_span, and command change not larger by more than 20 %.
VARIANTS = ('as_run', 'span', 'clear', 'clear_span', 'load', 'load20', 'clear_span_free', 'load_free', 'clear_span_nb', 'clear_span_in', 'force_full', 'load_full', 'clear_full')
P1_VARIANTS = tuple(f'p1{k}_free' for k in ('off', 'asrun', 'in7', 'in14', 'onestep', 'direct', 'nominal'))
NOMINAL_STRETCH = (3.e4, 3.e4, 6.e3)     # TwinSpec default (Style3D weft, warp, shear) before identification; the cells use 1230.9 (x0.041)


def hands(run, t):
    """Filtered hand positions (T, 2, 3) in corner order 2 (right), 3 (left) at wall times t, and the share of t with data near."""
    p = metrics.P
    b = hwdata.bag(run)
    g = np.arange(t[0] - 1, t[-1] + 1, 1 / 60)
    out = np.zeros((len(g), 2, 3))
    for i in range(2):                                      # bag: 0 left, 1 right -> corner 3, 2
        ok = np.isfinite(b['hands'][:, i]).all(1)
        _, x = hwdata.resample(b['hands_t'][ok], b['hands'][ok, i], 60., g[0], g[-1] + 1e-6)
        x = x[:len(g)] if len(x) >= len(g) else np.vstack((x, np.repeat(x[-1:], len(g) - len(x), 0)))
        x = hwdata.median_filter(hwdata.drop_jumps(g, x, p.v_jump), int(round(p.w_med_sec * 60)) | 1)
        good = np.isfinite(x).all(1)
        x = np.stack([np.interp(g, g[good], x[good, a]) for a in range(3)], 1)
        k = np.ones(9) / 9
        x = np.stack([np.convolve(np.pad(x[:, a], 4, mode='edge'), k, 'valid') for a in range(3)], 1)
        out[:, 1 - i] = x
    return np.stack([np.stack([np.interp(t, g, out[:, c, a]) for a in range(3)], 1) for c in range(2)], 1)


def simulate(rid, variant):
    os.environ.setdefault('WARP_CACHE_PATH', '/tmp/oarbots-fabric-audit-gpu')
    os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
    for p in ('src/fabric_twin', 'scripts/hw'):
        sys.path.insert(0, str(catalog.REPO / p))
    from fabric_twin.cbf import TwinCbf, default_settings_path, load_settings
    from fabric_twin.cloth import TwinCloth
    from fabric_twin.node import load_twin_config
    from fabric_twin.stretch import StretchGuard, StretchSpec
    from prediction_eval import obstacle_for
    run = catalog.BY_ID[rid]
    path = WORK / 'run' / f"{rid.replace('/', '_')}_{variant}.npz"
    if path.exists():
        return
    t0 = time.time()
    scale = 1.
    name_part = variant
    if '@s' in variant:
        name_part, k_ = variant.split('@s')
        scale = float(k_)
    free, base = name_part.endswith('_free'), name_part.removesuffix('_free')
    spec = obstacle_for(run.folder, load_twin_config(run.folder / 'cell/twin.yaml')[0])
    if scale != 1.:
        spec = replace(spec, stretch=tuple(scale * x for x in spec.stretch))
    cfg = hwdata.twin_cfg(run)
    rt, opt, gd = cfg['runtime'], cfg['cbf'], cfg['stretch_guard']
    tw = hwdata.twin(run)
    t_ns, pos, vel = tw['times_ns'], tw['positions'], tw['velocities']
    ct, cq = hwdata.corners(run)
    iv = hwdata.deadman_intervals(run)
    a, b = max(iv, key=lambda x: x[1] - x[0])                # the longest deadman interval: commands on without a break
    b = min(b, ct[-1] - .2)
    dt = spec.frame_dt
    t = np.arange(a, b, dt)                                  # wall time; grasp positions are stamped at their measurement
    H = hands(run, np.r_[t[0] - 1, t])[1:]
    Hc = hands(run, np.r_[t[0] - 2, t - HAND_DELAY])[1:]     # what the controller sees
    HV = np.gradient(Hc, dt, axis=0)
    s = np.linalg.norm(HV, axis=2, keepdims=True)
    Hc = Hc + HV * HAND_DELAY
    HV = HV * np.minimum(1., .5 / np.maximum(s, 1e-12))
    R = np.stack([np.interp(t[0], ct, cq[:, r, k]) for r in range(2) for k in range(3)]).reshape(2, 3)
    grips = np.vstack((R, H[0]))
    i0 = int(np.argmin(np.abs(t_ns / 1e9 - t[0])))
    cloth = TwinCloth(spec, grips)
    cloth.targets = cloth.to_twin(grips)
    cloth.set_state(pos[i0].astype(float), vel[i0].astype(float))
    cloth.set_external(np.zeros((cloth.count, 3)))
    hw = load_settings(default_settings_path())
    paper = replace(hw, prediction_grid_cells=14)
    load = replace(paper, tension_limit=FORCE, strain_enabled=True, weft_strain_limit=EXTENSION, warp_strain_limit=EXTENSION, shear_limit=SHEAR)
    make = lambda x: TwinCbf(cloth, x, int(opt['period']), float(opt['max_speed_mps']), float(opt['margin_m']))   # noqa: E731
    meter = make(load)                                      # only measures force and strain
    m = re.fullmatch(r'(force|load)_c(\d+)_t(\d+)', base)
    ncloth = None
    if m:
        kind, cells, lim = m[1], int(m[2]), float(m[3])
        ctrl = make(replace(load if kind == 'load' else replace(load, strain_enabled=False), prediction_grid_cells=cells, tension_limit=lim))
        use_guard = False
    elif base == 'as_run':
        ctrl, use_guard = (make(hw) if run.cbf else None), run.guard
    elif base.startswith('p1'):
        # Paper 1 ablations (paper1/PLAN.md S1, 4 Dec 2026): every one with the grasp-distance limit after the filter; run as *_free
        # (no workspace limits, author decision). in7/in14/onestep/direct/nominal predict clearance from the input-driven response.
        kind = base[2:]
        ctrl_s = {'off': None, 'asrun': hw, 'in7': hw, 'in14': paper, 'nominal': paper,
                  'onestep': replace(paper, horizon_frames=int(opt['period']), terminal_lookahead=0.),
                  'direct': replace(paper, alpha=1000.)}[kind]
        use_guard = True
        if kind == 'nominal':                                # pre-identification stretch in the filter's model only; the plant keeps the identified sheet
            ncloth = TwinCloth(replace(spec, stretch=NOMINAL_STRETCH), grips)
            ncloth.targets = ncloth.to_twin(grips)
            ncloth.set_state(pos[i0].astype(float), vel[i0].astype(float))
            ncloth.set_external(np.zeros((ncloth.count, 3)))
            ctrl = TwinCbf(ncloth, ctrl_s, int(opt['period']), float(opt['max_speed_mps']), float(opt['margin_m']))
        else:
            ctrl = None if ctrl_s is None else make(ctrl_s)
        if ctrl is not None and kind != 'asrun':
            input_driven(ctrl.controller)
    else:
        ctrl = {'none': None, 'span': None, 'clear': paper, 'clear_span': paper, 'load': load, 'load20': replace(load, tension_limit=FORCE_ALT),
                'clear_span_nb': replace(paper, observer_gain=0.), 'clear_span_in': paper, 'force_full': replace(hw, prediction_grid_cells=0, tension_limit=FORCE), 'load_full': replace(load, prediction_grid_cells=0),
                'clear_full': replace(hw, prediction_grid_cells=0)}[base]
        ctrl, use_guard = (None if ctrl is None else make(ctrl)), base in ('span', 'clear_span', 'clear_span_nb', 'clear_span_in')
    if m or base in ('clear_span_in', 'force_full', 'load_full', 'clear_full'):
        input_driven(ctrl.controller)
    guard = StretchGuard(spec.width_m, spec.height_m,
                         StretchSpec(edge_slack_m=float(gd['edge_slack_m']), diagonal_slack_m=float(gd['diagonal_slack_m']),
                                     alpha_per_s=float(gd['alpha_per_s']), max_speed_mps=float(gd['max_speed_mps'])),
                         cloth.grip_spans if spec.grip_insets_m else None)
    boxes, gain, cap = hwdata.boxes(run)
    # formation (node.set_formation)
    offset = grips[:2] - grips[2:]
    hor = offset.copy()
    hor[:, 2] = 0
    formation = offset - rt.get('formation_slack_m', .04) * hor / np.maximum(np.linalg.norm(hor, axis=1, keepdims=True), 1e-9)
    across = grips[1] - grips[0]
    across[2] = 0
    across /= max(np.linalg.norm(across), 1e-9)
    lat = rt.get('formation_lateral_slack_m', .02)
    formation[0] += lat * across
    formation[1] -= lat * across
    kf = rt.get('formation_gain_per_s', 2.)
    leader = np.zeros((2, 3))
    command, velocity, queue = np.zeros((2, 3)), np.zeros((2, 3)), deque([np.zeros((2, 3))] * int(round(DEAD / dt)))
    keep = {k: [] for k in ('t', 'robots', 'T', 'ext', 'clearance', 'span', 'command', 'nominal', 'clipped', 'status', 'eps')}
    eps, ms_all = np.zeros(7), []
    pairs = ((0, 1), (0, 2), (1, 3), (0, 3), (1, 2))
    status, R_last, lead_last = 0, R.copy(), np.zeros((2, 3))
    for n in range(len(t)):
        leader = leader + min(1., dt / .1) * (HV[n] - leader)
        if n % int(opt['period']) == 0:
            nominal = HV[n] + kf * (Hc[n] + formation - R)
            if ncloth is not None:                           # the nominal-model filter sees the plant's exact state
                ncloth.targets = cloth.targets.copy()
                ncloth.set_state(*cloth.state())
            if ctrl is None:
                sp = np.linalg.norm(nominal, axis=1, keepdims=True)
                command, status = nominal * np.minimum(1., .15 / np.maximum(sp, 1e-9)), 0
            else:
                command, dbg = ctrl.update(leader, nominal)
                status = {'feasible': 0, 'relaxed_soft': 1, 'relaxed_hard': 2}.get(dbg['status'], 3)
                ms_all.append(dbg.get('controller_ms', np.nan))
                eps = np.array([max(dbg['conformal']['clearance']), max(dbg['conformal']['tension']), max(dbg['conformal']['strain']),
                                dbg['worst_row_residual'].get('tension', -9), dbg['worst_row_residual'].get('strain', -9), *dbg['strain_ks'][:2]])
            if use_guard:
                command, _ = guard.filter(R, Hc[n], leader, command)
            R_last, lead_last = R.copy(), leader.copy()
            if ctrl is not None:
                ctrl.applied(command, leader)
        sent = command * np.minimum(1., cap / np.maximum(np.linalg.norm(command, axis=1, keepdims=True), 1e-9))
        clipped = False
        if not free:
            for r, name in enumerate(('blue', 'silver')):
                lo, hi = (np.asarray(x, float) for x in boxes[name])
                up, dn = np.where(R[r] >= hi, 0., gain * np.maximum(hi - R[r], 0)), np.where(R[r] <= lo, 0., gain * np.maximum(R[r] - lo, 0))
                w = np.clip(sent[r], -dn, up)
                clipped |= bool(np.abs(w - sent[r]).max() > .01)
                sent[r] = w
        queue.append(sent)
        velocity = velocity + (1 - np.exp(-dt / LAG)) * (DELIVERY * queue.popleft() - velocity)
        R = R + velocity * dt
        grips = np.vstack((R, H[n]))
        cloth.step(grips)
        if n % 4 == 0:
            q, _ = cloth.state_twin()
            d, _, T, _ = meter.controller._measure(q)
            m = meter.controller.fine_strain.measures(q)
            for k, x in dict(t=t[n], robots=R.copy(), T=T, ext=float(m[:, :2].max()), clearance=float(d.min()),
                             span=[float(np.linalg.norm(grips[j] - grips[i])) for i, j in pairs], command=command.copy(),
                             nominal=nominal.copy(), clipped=clipped, status=status, eps=eps).items():
                keep[k].append(x)
    res = {k: np.array(v) for k, v in keep.items()}
    rec = np.stack([np.stack([np.interp(res['t'], ct, cq[:, r, k]) for k in range(3)], 1) for r in range(2)], 1)
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, controller_ms=np.array(ms_all), recorded=rec, hands=H[::4][:len(res['t'])], margin=float(opt['margin_m']), **res)
    e = np.linalg.norm(res['robots'] - rec, axis=2)
    print(f"{rid} {variant}: {len(t) * dt:.0f} s, robots vs recorded {100 * np.median(e):.1f} cm (p95 {100 * np.percentile(e, 95):.1f}), clearance min "
          f"{100 * res['clearance'].min():.1f} cm, force p95 {np.percentile(res['T'][:, :2].max(1), 95):.1f} max {res['T'][:, :2].max():.1f} N, "
          f"{time.time() - t0:.0f} s", flush=True)


def one(args):
    simulate(*args)


def run(a):
    runs = [r for r in catalog.closed_loop() if r.experiment in ('E3', 'E4') and (not a.runs or any(x in r.id for x in a.runs))]
    jobs = [(r.id, v) for r in runs for v in (a.variants or VARIANTS)]
    if a.workers <= 1:
        for j in jobs:
            one(j)
    else:
        with ProcessPoolExecutor(a.workers) as pool:
            list(pool.map(one, jobs))
    if not a.runs:
        write_provenance(WORK, step='closed run', params=dict(dead=DEAD, lag=LAG, delivery=DELIVERY, hand_delay=HAND_DELAY, force=FORCE,
                                                              extension=EXTENSION), runs=runs)


def report(a):
    OUT.mkdir(parents=True, exist_ok=True)
    files = {}
    for r in catalog.closed_loop():
        for v in VARIANTS:
            p = WORK / 'run' / f"{r.id.replace('/', '_')}_{v}.npz"
            if p.exists():
                files.setdefault(v, {})[r.id] = dict(np.load(p))
    common = sorted(set.intersection(*(set(x) for x in files.values())))
    rest = np.array([.84, .84, .84, .84 * 2 ** .5, .84 * 2 ** .5])
    rng = np.random.default_rng(0)
    out = dict(carries=len(common), limits=dict(force_n=FORCE, extension=EXTENSION))
    print(len(common), 'carries with every variant')

    def share(per):
        b = [np.concatenate([per[i] for i in rng.integers(0, len(per), len(per))]).mean() for _ in range(2000)]
        return dict(share=float(np.concatenate(per).mean()), ci=[float(x) for x in np.percentile(b, [2.5, 97.5])])
    e = [np.linalg.norm(files['as_run'][i]['robots'] - files['as_run'][i]['recorded'], axis=2).ravel() for i in common]
    out['check_robot_position_cm'] = dict(median=float(100 * np.median(np.concatenate(e))), p95=float(100 * np.percentile(np.concatenate(e), 95)),
                                          median_over_carries=float(100 * np.median([np.median(x) for x in e])))
    groups = dict(all=common, overpull=[i for i in common if catalog.BY_ID[i].experiment == 'E4'], e3=[i for i in common if catalog.BY_ID[i].experiment == 'E3'])
    for (g, ids), (v, d) in ((x, y) for x in groups.items() for y in files.items()):
        if not ids:
            continue
        x = [d[i] for i in ids]
        T, ext, cl = [y['T'][:, :2].max(1) for y in x], [100 * y['ext'] for y in x], [100 * y['clearance'] for y in x]
        over = [(a_ > FORCE) | (b_ > 100 * EXTENSION) for a_, b_ in zip(T, ext)]
        ch = [100 * np.linalg.norm(y['command'] - y['nominal'], axis=2).max(1) for y in x]
        cc = np.concatenate
        res = out.setdefault(g, {})[v] = dict(samples=len(cc(T)), force_p95=float(np.percentile(cc(T), 95)), force_max=float(cc(T).max()),
                      extension_p95=float(np.percentile(cc(ext), 95)), extension_max=float(cc(ext).max()), over_limit=share(over),
                      contact=share([c < 0 for c in cl]), below_desired=share([c < 100 * y['margin'] for c, y in zip(cl, x)]),
                      clearance_p5=float(np.percentile(cc(cl), 5)), clearance_min=float(cc(cl).min()),
                      beyond_rest=share([((y['span'] - rest).max(1) > 0) for y in x]), clipped=share([y['clipped'].astype(bool) for y in x]),
                      command_change_cm_s=float(cc(ch).mean()), relaxed=share([y['status'] > 0 for y in x]),
                      carries_over=int(sum(o.any() for o in over)), carries_contact=int(sum((c < 0).any() for c in cl)))
        print(f"{g:9s}{v:16s} over {100 * res['over_limit']['share']:5.2f} %  F p95 {res['force_p95']:5.1f} max {res['force_max']:6.1f}  ext p95 {res['extension_p95']:4.1f} "
              f"max {res['extension_max']:5.1f} %  contact {100 * res['contact']['share']:5.2f} % ({res['carries_contact']})  below desired {100 * res['below_desired']['share']:5.1f} %  "
              f"clipped {100 * res['clipped']['share']:4.0f} %  beyond rest {100 * res['beyond_rest']['share']:5.2f} %  change {res['command_change_cm_s']:.1f}  relaxed {100 * res['relaxed']['share']:.0f} %")
    (OUT / 'closed.json').write_text(json.dumps(out, indent=1) + '\n')
    write_provenance(OUT, step='closed report', params={}, runs=[catalog.BY_ID[i] for i in common])


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('step', choices=('run', 'report'))
    p.add_argument('--runs', nargs='*')
    p.add_argument('--variants', nargs='*')
    p.add_argument('--workers', type=int, default=1)
    args = p.parse_args()
    (run if args.step == 'run' else report)(args)
