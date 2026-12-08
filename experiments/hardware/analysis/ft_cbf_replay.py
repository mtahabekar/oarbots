#!/usr/bin/env python3
"""Open-loop replay of a recorded 8 Dec force carry through the CBF as run and with FT=on (2026-12-08).

For every recorded CBF update with commands enabled: the recorded twin state (twin.npz, nearest frame), grips,
leader and nominal velocities go into a fresh twin and two controllers built from the run's own cbf_force.json:
  as_run: the settings the carry used (model force at all four corners, strain rows on);
  ft:     FT=on as fabric_run.sh writes it (tension rows at the robot grips only, strain rows off) with the recorded
          calibrated wrist force through the online filter (fabric_twin/force_filter.py), offset at the first enabled
          update and anchored to the twin's force there, exactly as fabric_twin/node.py does.
Open loop: the recorded arms did not respond to these commands, so this shows feasibility and the direction and size
of the force rows' correction, not closed-loop behaviour. Read only; GPU or CPU.

Since the live_125135 fix: measured force enters as a magnitude (the CBF keeps the model's direction) and the offset
is the median filtered force over the 1 s before the first enable. Runs without world_forces.npz (FT=on runs) use
the filtered force their twin logged (wrist_force.filtered, ~15 Hz). Also reported: each robot's velocity away from
the sheet centre (mean of the four grips), m/s, for the nominal, the command actually sent and each replayed command.

Usage: ~/venvs/fabric_ros/bin/python experiments/hardware/analysis/ft_cbf_replay.py live_111441 [every]
"""
import gzip
import json
import os
import sys
from dataclasses import replace
from pathlib import Path

os.environ.setdefault('WARP_CACHE_PATH', '/tmp/oarbots-fabric-audit-gpu')
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
for p in (REPO / 'src/fabric_twin', REPO / 'scripts/hw', HERE):
    sys.path.insert(0, str(p))
from fabric_twin.cbf import GripPull, TwinCbf, load_settings  # noqa: E402
from fabric_twin.cloth import TwinCloth  # noqa: E402
from fabric_twin.force_filter import WristForceFilter  # noqa: E402
from fabric_twin.node import load_twin_config  # noqa: E402
from prediction_eval import obstacle_for  # noqa: E402

DAY = '2026-12-08_fabric_run'
ROBOTS = ('blue', 'silver')


def main():
    # WITHDRAWN (8 Dec afternoon): the measured-force path in the CBF (controller.measured_tension) was removed; the
    # wrist F/T is recorded only. Kept as the record of the replay that showed the design was ill-posed (lab log).
    if not hasattr(__import__('capsule_cbf.sensitivity_cbf', fromlist=['x']).SensitivityCbfController, 'measured_tension'):
        sys.exit('ft_cbf_replay: the measured-force CBF path it replays was removed on 8 Dec (see the lab log)')
    name, every = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 1
    folder = REPO / 'experiments/hardware/sessions' / DAY / name
    data = Path('/home/taha/fabric_hw_data') / f'{DAY}_{name}'
    out_dir = REPO / 'experiments/hardware/results/ft_online_design' / name
    out_dir.mkdir(parents=True, exist_ok=True)
    twin_cfg = yaml_load(folder / 'cell/twin.yaml')
    spec = obstacle_for(folder, load_twin_config(folder / 'cell/twin.yaml')[0])
    opt = twin_cfg['cbf']
    as_run = load_settings(opt['config'].replace(str(opt['config']).split('/cell/')[0], str(folder)))
    ft_cfg = replace(as_run, tension_corners=(0, 1), strain_enabled=False)
    tw = np.load(data / 'twin.npz')
    t_state = tw['times_ns']/1e9
    ct, cq = tw['corners_ns']/1e9, tw['corners'].astype(float)
    rows = [json.loads(line) for line in gzip.open(folder / 'twin.cbf.jsonl.gz', 'rt')]
    logged = [r for r in rows if r.get('twin_time') is not None and (r.get('wrist_force') or {}).get('filtered')]
    rows = [r for r in rows if r.get('twin_time') is not None and r.get('commands_enabled') and r.get('leader_velocity')]
    world_path = REPO / f'experiments/hardware/results/postfit_six/calibrated_ft/{name}/world_forces.npz'
    world = np.load(world_path) if world_path.exists() else None
    delay = float(twin_cfg.get('runtime', {}).get('delay_sec', .15))

    cl = TwinCloth(spec, cq[np.searchsorted(ct, rows[0]['twin_time'])])
    period, speed, margin = int(opt.get('period', 4)), float(opt.get('max_speed_mps', .1)), opt.get('margin_m')
    ctl = {k: TwinCbf(cl, s, period, speed, margin) for k, s in (('as_run', as_run), ('ft', ft_cfg))}
    mech = GripPull(cl)

    # Online filter over the whole stream; the controller at twin time t sees the newest output by t + delay.
    filt = {}
    for k, r in enumerate(ROBOTS):
        if world is None:   # the twin's own logged filter output, at its twin time
            ts = np.array([x['twin_time']-delay for x in logged if x['wrist_force']['filtered'][k] is not None])
            ys = np.array([x['wrist_force']['filtered'][k] for x in logged if x['wrist_force']['filtered'][k] is not None])
            filt[r] = (ts, ys)
            continue
        f = WristForceFilter()
        ts, ys = [], []
        for ti, xi in zip(world[r+'_t'], world[r+'_world']):
            y = f.update(ti, xi)
            if y is not None:
                ts.append(ti); ys.append(y.copy())
        filt[r] = (np.array(ts), np.array(ys))

    def measured(t):
        out = []
        for r in ROBOTS:
            ts, ys = filt[r]
            i = np.searchsorted(ts, t, side='right')-1
            out.append(ys[i] if i >= 0 and t-ts[i] <= .25 else np.full(3, np.nan))
        return np.array(out)

    t_enable = rows[0]['twin_time']+delay
    before = []
    for r in ROBOTS:
        ts, ys = filt[r]
        m = (ts > t_enable-1.8) & (ts <= t_enable-.8)   # the second before the press (rebuild ~0.8 s)
        before.append(np.median(ys[m], axis=0) if m.any() else np.full(3, np.nan))
    tare_measured, tare = np.array(before), None

    def away(corners, v):
        centre = corners.mean(axis=0)
        return [float((corners[k]-centre) @ v[k]/np.linalg.norm(corners[k]-centre)) for k in range(2)]
    log = []
    for n, row in enumerate(rows[::every]):
        t = row['twin_time']
        i = int(np.clip(np.searchsorted(t_state, t), 0, len(t_state)-1))
        g = cq[int(np.clip(np.searchsorted(ct, t), 0, len(ct)-1))]
        cl.targets = cl.to_twin(g)
        cl.set_state(tw['positions'][i].astype(float), tw['velocities'][i].astype(float))
        leader, nominal = np.array(row['leader_velocity']), np.array(row['nominal_velocity'])
        m = measured(t+delay)
        if tare is None and np.isfinite(tare_measured).all():
            tare = (tare_measured, np.asarray(mech.world())[:2])
        used = m-tare[0]+tare[1] if tare is not None else np.full((2, 3), np.nan)
        sizes = np.full(4, np.nan)
        ok = np.isfinite(used).all(1)
        sizes[:2][ok] = np.linalg.norm(used[ok], axis=1)
        ctl['ft'].controller.measured_tension = sizes
        entry = dict(t=t, used_norm=np.linalg.norm(used, axis=1).tolist(),
                     model_norm=np.linalg.norm(np.asarray(mech.world())[:2], axis=1).tolist(), nominal=nominal.tolist(),
                     away_nominal=away(g, nominal), away_sent=away(g, np.array(row['follower_command'])))
        for k, c in ctl.items():
            cmd, dbg = c.update(leader, nominal)
            c.applied(np.array(row['follower_command']), leader)   # what the arms were actually sent
            entry[k] = dict(status=dbg['status'], slack_hard=dbg['slack_hard'], command=cmd.tolist(), away=away(g, cmd),
                            correction=float(np.linalg.norm(cmd-nominal)), tension=dbg['tension'][:2],
                            conformal_tension=dbg['conformal']['tension'], conformal_clearance=dbg['conformal']['clearance'],
                            worst=dbg.get('worst_row_residual'), min_clearance=dbg.get('min_clearance'))
        log.append(entry)
        if n % 200 == 0:
            print(name, n, entry['ft']['status'], np.round(entry['used_norm'], 2), flush=True)
    summary = {}
    for k in ctl:
        st = np.array([e[k]['status'] for e in log])
        sh = np.array([e[k]['slack_hard'] for e in log])
        corr = np.array([e[k]['correction'] for e in log])
        summary[k] = dict(updates=len(log), status={s: float(np.mean(st == s)) for s in np.unique(st)},
                          slack_hard_p50_p95=np.percentile(sh, [50, 95]).tolist(),
                          correction_mps_p50_p95=np.percentile(corr, [50, 95]).tolist())
    for key in ('away_nominal', 'away_sent'):
        a = np.array([e[key] for e in log]); summary[key+'_mean_p95'] = [a.mean(0).tolist(), np.percentile(a, 95, 0).tolist()]
    for k in ctl:
        a = np.array([e[k]['away'] for e in log]); summary[k]['away_mean_p95'] = [a.mean(0).tolist(), np.percentile(a, 95, 0).tolist()]
    used = np.array([e['used_norm'] for e in log])
    summary['measured_used_n_p50_p95_max'] = {r: np.nanpercentile(used[:, j], [50, 95, 100]).tolist() for j, r in enumerate(ROBOTS)}
    summary['tare'] = None if tare is None else dict(measured=tare[0].tolist(), model=tare[1].tolist())
    (out_dir / 'replay.json').write_text(json.dumps(dict(summary=summary, log=log)))
    print(json.dumps(summary, indent=1))


def yaml_load(path):
    import yaml
    return yaml.safe_load(Path(path).read_text())


if __name__ == '__main__':
    main()
