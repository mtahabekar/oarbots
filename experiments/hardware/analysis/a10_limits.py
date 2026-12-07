#!/usr/bin/env python3
"""A10. Workspace limits and collision episodes of the hardware carries, for paper_claude/v6. `fabric_run.sh paper a10 run`.

  limits     bridge.yaml boxes (relative to the grasp pose), where they act (the velocity bridge on each robot, after the filter and
             the safeguard), share of commanded updates in which they changed the command by more than 1 cm/s and by how much, per
             condition, per carry range, and per face; whether they acted in Fig. 3's interval (21 Nov live_164441, 101.7-108.7 s)
  episodes   all collision episodes with the filter on (A2, M2), by what held the robots at the collision frames (A9-independent:
             results/paper/walls), with depth, duration and the twin's clearance error; and the signed twin error when near
Outputs: limits.json, episodes.json.
"""
import csv
import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from a11_arm import wall  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'a10'


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    per, near = {}, []
    for r in catalog.closed_loop():
        u, c = metrics.updates(r), hwdata.cbf(r)
        cm = u['commanded']
        boxes, gain, cap = hwdata.boxes(r)
        v = np.nan_to_num(c['final'])
        w = v.copy()
        for i, n in enumerate(('blue', 'silver')):
            lo, hi = boxes[n]
            w[:, i] = wall(v[:, i], u['grip'][:, i], lo, hi, gain)
        d = 100 * np.linalg.norm(w - v, axis=2).max(1)
        per[r.id] = dict(run=r, share=float(u['m10'][cm].mean()), change=d[cm], clipped=u['m10'][cm], faces=u['m10_faces'][cm].sum(0), n=int(cm.sum()),
                         up_block=float((u['m10c_faces'][:, [metrics.FACES.index('Bz+'), metrics.FACES.index('Sz+')]].any(1))[cm].mean()))
        near.append(dict(run=r, real=u['real_clear'][cm], twin=u['twin_clear'][cm], cbf=r.cbf))
    out = dict(boxes_relative_to_grasp_cm=dict(x=15, y=12, z_down=33, z_up=9), gain_per_s=2.0, speed_cap_m_s=.15,
               source='experiments/hardware/cell/bridge.yaml; applied in the velocity bridge, after filter and safeguard')
    for name, sel in (('all', lambda r: True), ('E3 on', lambda r: r.experiment == 'E3' and r.cbf), ('E3 off', lambda r: r.experiment == 'E3' and not r.cbf),
                      ('filter on', lambda r: r.cbf)):
        x = [p for p in per.values() if sel(p['run'])]
        ch, cl = np.concatenate([p['change'] for p in x]), np.concatenate([p['clipped'] for p in x])
        faces = sum(p['faces'] for p in x)
        top = sorted(zip(metrics.FACES, faces / faces.sum()), key=lambda z: -z[1])[:5]
        out[name] = dict(carries=len(x), updates=int(len(ch)), clipped_share=float(cl.mean()), per_carry_min=float(min(p['share'] for p in x)),
                         per_carry_max=float(max(p['share'] for p in x)), median_change_when_clipped_cm_s=float(np.median(ch[cl])),
                         p95_change_cm_s=float(np.percentile(ch[cl], 95)), faces={f: float(s) for f, s in top},
                         upward_correction_blocked_share=float(np.average([p['up_block'] for p in x], weights=[p['n'] for p in x])))
    # Fig. 3 interval
    run = catalog.BY_ID['11-21/live_164441']
    u, c = metrics.updates(run), hwdata.cbf(run)
    t0 = hwdata.deadman_intervals(run)[0][0]
    enc = np.load('/media/taha/ExtermeLinux/paper/paper_claude/v6/plot_data/encounter.npz', allow_pickle=True)
    out['fig3'] = dict(keys=list(enc.files))
    (OUT / 'limits.json').write_text(json.dumps(out, indent=1) + '\n')
    # episodes
    rows = list(csv.DictReader(open(catalog.RESULTS / 'walls/contact_walls.csv')))
    ep = dict(episodes=len(rows), carries=len({r['run'] for r in rows}), filter_on_carries=sum(r.cbf for r in catalog.closed_loop()),
              groups=dict(Counter(r['group'] for r in rows)), duration_s=dict(
                  median=float(np.median([float(r['end']) - float(r['start']) for r in rows]))),
              frames=int(sum(int(r['contact_m2']) for r in rows)),
              frames_by_group={g: int(sum(int(r['contact_m2']) for r in rows if r['group'] == g)) for g in {r['group'] for r in rows}},
              twin_error_cm=dict(median=float(np.median([float(r['twin_error_cm']) for r in rows])), min=float(min(float(r['twin_error_cm']) for r in rows)),
                                 max=float(max(float(r['twin_error_cm']) for r in rows)), over_9p5=int(sum(float(r['twin_error_cm']) > 9.5 for r in rows))),
              upward_face_share={f: float(np.mean([f in r['faces'] for r in rows])) for f in ('Bz+', 'Sz+', 'By-', 'Sy-', 'By+', 'Sy+')},
              hand_over_15=int(sum(float(r['over_cap']) > .5 for r in rows)))
    # signed clearance error twin - depth when the observed sheet is close
    for lab, sel in (('filter_on', lambda d: d['cbf']),):
        real, twin = np.concatenate([d['real'] for d in near if sel(d)]), np.concatenate([d['twin'] for d in near if sel(d)])
        e = 100 * (twin - real)
        ok = np.isfinite(e)
        ep[f'twin_minus_depth_clearance_cm_{lab}'] = {
            'all': [float(x) for x in np.percentile(e[ok], [5, 50, 95])],
            'observed below 15 cm': [float(x) for x in np.percentile(e[ok & (real < .15)], [5, 50, 95])],
            'twin below 15 cm': [float(x) for x in np.percentile(e[ok & (twin < .15)], [5, 50, 95])],
            'share over 9.5 cm, twin below 15 cm': float((e[ok & (twin < .15)] > 9.5).mean())}
    (OUT / 'episodes.json').write_text(json.dumps(ep, indent=1) + '\n')
    write_provenance(OUT, step='a10 run', params={}, runs=catalog.closed_loop())
    print(json.dumps(dict(limits=out, episodes=ep), indent=1))


if __name__ == '__main__':
    main()
