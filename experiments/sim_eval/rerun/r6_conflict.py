#!/usr/bin/env python3
"""R6. Controlled violations: no-solution pulls and the conflict between the stretch guard and obstacle avoidance, on
the clean bench (docs/fabric-analysis-procedure.md §9.2, redefined 2026-11-25 by the user). `fabric_run.sh rerun r6 <step>`:

  run    the R3 carry at a peak 0.10 m/s over the default box, with the hands lowered deeper and deeper so that keeping
         the margin needs a sheet the guard does not allow: descent 0.50 m (feasible, the R3 reference), 0.65 m and
         0.80 m (hands at 0.25 m, below the 0.32 m box top). Same plant and identified twin as R3. Settings:
           system       the CBF, then the stretch guard (guard priority; the loop as built)
           clearance    the guard shapes the nominal and the CBF has the last word (stretch_guard.priority clearance)
           guard_off    the CBF alone
           cbf_off      the guard alone
         at every descent; and at 0.80 m the guard's gain 1 and 4 /s, slack 2 and 5 cm, and the CBF's barrier rate 1 and
         4 /s (one at a time around the system's 2 /s, 3.5 cm, 2 /s); the system at 0.80 m twice more (reproducibility).
         Not tried: a weighted single-QP combination of guard and clearance rows (the CBF's clearance rows share one
         uniform slack in capsule_cbf.qp; their weights are the barrier rate and the margin).
  score  results_rerun/r6/runs.csv, each layer on its own objective: the CBF on the true clearance and contact; the
         stretch guard on the fabric (it protects the sheet from tearing and from slipping out of the grip, it is not
         obstacle avoidance): the largest stretch of a guarded grip pair beyond its rest length, the time stretched and
         beyond the guard's limit, the true robot-grip pull; plus the CBF's no-solution share and the guard's action
  figure tradeoff.pdf/png: each layer's objective against the other: true minimum clearance (CBF) against the
         largest stretch of the sheet beyond its rest length (guard), per descent and setting
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402

OUT = common.RERUN / 'r6'
RES = common.RESULTS / 'r6'
V = 0.10
MATERIAL = 'S'
BASE = ('system', 'clearance', 'guard_off', 'cbf_off')
VARIANTS = {'guard_a1': dict(guard_alpha=1.), 'guard_a4': dict(guard_alpha=4.), 'slack_2': dict(slack=.02),
            'slack_5': dict(slack=.05), 'cbf_a1': dict(cbf_alpha=1.), 'cbf_a4': dict(cbf_alpha=4.)}


def runs():
    out = [dict(setting=s, descent=d, repeat=1) for d in (.50, .65, .80) for s in BASE]
    out += [dict(setting=s, descent=.80, repeat=1) for s in VARIANTS]
    out += [dict(setting='system', descent=.80, repeat=r) for r in (2, 3)]
    return out


def name(c):
    return f"r6_d{c['descent']:.2f}_{c['setting']}_r{c['repeat']}"


def cbf_json(alpha):
    path = OUT / 'configs' / f'cbf_alpha{alpha:g}.json'
    c = json.loads((common.REPO / 'src/fabric_twin/config/cbf.json').read_text())
    c['alpha'] = float(alpha)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(c, indent=1))
    return path


def run(a):
    ident = common.identified_material('fine', MATERIAL)
    if ident is None:
        raise SystemExit('R2 has not identified the fine plant yet')
    for c in runs():
        n = name(c)
        if a.filter and a.filter not in n:
            continue
        s = VARIANTS.get(c['setting'], {})
        script = OUT / 'scripts' / f"carry_v{V:.2f}_d{c['descent']:.2f}.npz"
        script.parent.mkdir(parents=True, exist_ok=True)
        duration, window = common.carry_script(script, V, descent=c['descent'])
        guard = dict(alpha_per_s=s.get('guard_alpha', 2.), edge_slack_m=s.get('slack', .035),
                     diagonal_slack_m=s.get('slack', .035),
                     priority='clearance' if c['setting'] == 'clearance' else 'guard')
        extra = {'stretch_guard': guard}
        if 'cbf_alpha' in s:
            extra['cbf'] = dict(config=str(cbf_json(s['cbf_alpha'])))
        twin = OUT / 'configs' / f'{n}.yaml'
        common.clean_twin(twin, stretch_scale=ident[0], bend_scale=ident[1], cbf=c['setting'] != 'cbf_off',
                          guard=c['setting'] != 'guard_off', extra=extra, comment=f'R6 {n}')
        # Ideal grips (2026-11-25): in deep pulls the CBF moves the robot grips 45-50 cm sideways, beyond what the plant's
        # arms reach from their fixed bases; they then fell behind and flipped their wrists, dragging the grips (14 of the
        # first 20 runs, kept in r6/arm_limited/). The cloth's robot grips now follow the twin's commands exactly and the
        # twin and estimator measure them there (common.isaac_run ideal_grips); the arms follow as they can (wrist
        # cameras), so the plant's grasp-orientation check is relaxed.
        common.isaac_run(OUT / n, hand_script=script, duration=duration, twin_yaml=twin,
                         sheet_args=common.material_args(MATERIAL) + common.STRUCTURES['fine'],
                         plant=['--grasp-tolerance-deg', '180'], ideal_grips=True,
                         manifest=dict(study='R6-conflict', name=n, condition=c['setting'], setting=s, repeat=c['repeat'],
                                       grasp_tolerance_deg=180,
                                       leader_speed=V, descent_m=c['descent'], material=MATERIAL, margin_m=.095,
                                       twin_scales=dict(stretch=ident[0], bend=ident[1]), motion_window_s=window))
    common.write_provenance(RES / 'runs', step='r6 run', params=dict(runs=runs(), variants=VARIANTS, speed=V),
                            datasets=sorted(OUT.glob('r6_*')))


def score(a):
    import score as sc
    rows = []
    for d in sorted(OUT.glob('r6_*')):
        if not (d / 'manifest.json').exists():
            continue
        s = json.loads((d / 'score_rerun.json').read_text()) if (d / 'score_rerun.json').exists() and not a.force \
            else sc.score(d)
        m = json.loads((d / 'manifest.json').read_text())
        if 'stretch_max_pct' not in s:      # fabric metrics added after some runs were scored (cheap: corners only)
            with np.load(d / 'truth.npz') as z:
                s.update(sc.fabric_metrics(z['times_ns'] / 1e9, z['corners'], m['motion_window_s']))
        rows.append(dict(name=d.name, setting=m['condition'], descent_m=m['descent_m'], repeat=m['repeat'],
                         stretch_max_pct=s.get('stretch_max_pct'), stretched_s=s.get('stretched_s'),
                         over_guard_limit_s=s.get('over_guard_limit_s'),
                         **{k: s.get(k) for k in ('true_min_m', 'true_p5_m', 'contact_time_s', 'below_margin_s',
                                                  'pull_robot_p95_n', 'pull_robot_max_n', 'robot_z_min_m',
                                                  'formation_error_p95_m', 'twin_capsule_min_m', 'relaxed_share',
                                                  'guard_active_share', 'guard_min_slack_m')}))
        print(f"{d.name:30s} min {100 * rows[-1]['true_min_m']:6.1f} cm  contact {rows[-1]['contact_time_s']:.2f} s  "
              f"pull p95 {rows[-1].get('pull_robot_p95_n') or np.nan:.1f} N  relaxed {rows[-1].get('relaxed_share') or 0:.2f}",
              flush=True)
    RES.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(RES / 'runs.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)
    common.write_provenance(RES, step='r6 score', inputs=[RES / 'runs.csv'], datasets=sorted(OUT.glob('r6_*')))


def figure(a):
    sys.path.insert(0, str(common.ANALYSIS))
    import matplotlib.pyplot as plt
    import plotstyle as ps
    ps.setup()
    rows = list(csv.DictReader(open(RES / 'runs.csv')))
    fig, axes = plt.subplots(1, 3, figsize=(ps.DOUBLE_COLUMN, 2.4), sharey=True)
    for ax, d in zip(axes, (.50, .65, .80)):
        sel = [r for r in rows if abs(float(r['descent_m']) - d) < 1e-6]
        for r in sel:
            k = (list(BASE) + list(VARIANTS)).index(r['setting'])
            x, y = float(r['stretch_max_pct'] or np.nan), 100 * float(r['true_min_m'])
            ax.plot(x, y, ps.MARKERS[k % len(ps.MARKERS)], color=ps.color(k), ms=4)
            ax.annotate(r['setting'], (x, y), fontsize=5, color=ps.INK2, xytext=(3, 2), textcoords='offset points')
        ax.axhline(0, color=ps.INK2, lw=.6)
        ax.axvline(0, color=ps.INK2, lw=.6)
        ax.set_xscale('symlog', linthresh=1.)
        ax.set_title(f'hands lowered {d:.2f} m')
        ax.set_xlabel('largest grip-pair stretch beyond rest (%)')
    axes[0].set_ylabel('true min. clearance (cm)')
    fig.tight_layout()
    for ext in ('pdf', 'png'):
        fig.savefig(RES / f'tradeoff.{ext}', dpi=200)
    common.write_provenance(RES / 'figure', step='r6 figure', inputs=[RES / 'runs.csv'])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['run', 'score', 'figure'])
    ap.add_argument('--filter', default='')
    ap.add_argument('--force', action='store_true')
    a = ap.parse_args()
    dict(run=run, score=score, figure=figure)[a.step](a)


if __name__ == '__main__':
    main()
