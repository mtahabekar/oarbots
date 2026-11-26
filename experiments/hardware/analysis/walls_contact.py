#!/usr/bin/env python3
"""Workspace walls at the CBF-on contact frames (moment review, docs/fabric-moment-review-protocol.md §4).
`fabric_run.sh paper walls <step>`:

  run    For every CBF-on contact episode (a2/episodes.csv, contact_m2 > 0): the CBF updates nearest the episode's
         contact frames (depth >= 3 points inside the prism, M2), and per update whether each robot's grip (TF) was
         within d_face of a face of its workspace box (bridge.yaml: the MoveIt-swept box, M11), whether that wall clipped
         the CBF's own correction (M10c) or the guard's (coverage_timeline.guard_blocked), whether the guard opposed the CBF (M9) or was speed-limited (M8), whether the
         CBF asked for more than the 0.15 m/s cap (M24) and whether it relaxed clearance (M6).
         Group (precedence, shares over the contact updates):
           wall_blocking     M10c >= 0.5: the wall held back the correction the CBF computed (authority-limited)
           span_limited      M9 | M8 >= 0.5, robots not wall-blocked
           at_wall_only      a robot at a face (M11) >= 0.5, but the wall did not block the CBF's correction
           speed_associated  robots clear of the walls, the person's hands faster than the robots' cap (hand p95)
           unresolved        none of these
         The twin's error is kept beside every group: at each contact frame, the twin's clearance (nearest update) minus
         the real clearance; the episode's median (as A2 step 6).
         A blocked correction is measured; it does not show that no other admissible motion existed (evidence level
         for "unavoidable" stays log_consistent).
  apply  Write the result into experiments/hardware/review/interval_review.csv rows seed_contact_* that are still
         log_seed (rows a person has reviewed are never touched).
Outputs: results/paper/walls/contact_walls.csv, summary.json, provenance.
"""
import argparse
import csv
import json
import sys
from collections import Counter
from datetime import date
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from coverage_timeline import guard_blocked  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'walls'
FORM = catalog.REPO / 'experiments/hardware/review/interval_review.csv'
HALF = .5
ORDER = ('wall_blocking', 'span_limited', 'at_wall_only', 'speed_associated', 'unresolved')
TEXT = dict(
    wall_blocking='authority_limited: workspace wall blocked the CBF correction (not countered within the workspace)',
    span_limited='span_limited: the stretch guard opposed the CBF; robots not blocked by a wall',
    at_wall_only='at_wall_only: a robot at its workspace face, but the wall did not block the CBF correction',
    speed_associated='speed_associated: robots clear of the walls; hands faster than the robots\' 0.15 m/s cap',
    unresolved='unresolved: robots clear of the walls, no guard or speed limit; candidate CBF/twin shortfall')


def episode_rows():
    eps = [e for e in csv.DictReader(open(catalog.RESULTS / 'a2/episodes.csv')) if float(e['contact_m2']) > 0]
    out = []
    for e in eps:
        run = catalog.BY_ID[e['run']]
        u, fr = metrics.updates(run), metrics.frames(run)
        t0, t1 = float(e['start']), float(e['end'])
        cf = fr['window'] & (fr['t'] >= t0) & (fr['t'] <= t1) & (np.nan_to_num(fr['inside_n']) >= 3)
        near = np.clip(np.searchsorted(u['t'], fr['t'][cf]), 0, len(u['t']) - 1)
        ci = np.unique(near)
        twin_c, real_c = 100 * u['twin_clear'][near], 100 * fr['real_clear'][cf]
        share = lambda m: float(m[ci].mean()) if len(ci) else np.nan  # noqa: E731
        faces = u['m11_faces'][ci].mean(0) if len(ci) else np.zeros(len(metrics.FACES))
        _, _, cap = hwdata.boxes(run)
        gb = guard_blocked(run, u, hwdata.cbf(run)).any(1)
        s = dict(wall_block=share(u['m10c']), wall_block_guard=share(gb), at_face=share(u['m11']), blue_at_face=share(u['m11_faces'][:, :6].any(1)),
                 silver_at_face=share(u['m11_faces'][:, 6:].any(1)), guard=share(u['m9'] | u['m8']),
                 over_cap=share(u['m24']), relaxed=share(u['m6']))
        hand95 = float(e['hand_speed_p95'])
        if s['wall_block'] >= HALF:
            group = 'wall_blocking'
        elif s['guard'] >= HALF:
            group = 'span_limited'
        elif s['at_face'] >= HALF:
            group = 'at_wall_only'
        elif hand95 > cap:
            group = 'speed_associated'
        else:
            group = 'unresolved'
        out.append(dict(run=e['run'], label=e['label'], episode=e['episode'], start=e['start'], end=e['end'],
                        contact_m2=int(e['contact_m2']), contact_updates=len(ci),
                        **{k: round(v, 2) for k, v in s.items()},
                        faces=json.dumps({metrics.FACES[i]: round(float(faces[i]), 2) for i in np.flatnonzero(faces >= .1)}),
                        hand_p95_cm_s=round(100 * hand95, 1), twin_at_contact_cm=round(float(np.nanmedian(twin_c)), 1),
                        real_at_contact_cm=round(float(np.nanmedian(real_c)), 1),
                        twin_error_cm=round(float(np.nanmedian(twin_c - real_c)), 1), a2_strict=e['primary_strict'], group=group))
    return out


def run_step(_a):
    rows = episode_rows()
    OUT.mkdir(parents=True, exist_ok=True)
    with open(OUT / 'contact_walls.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    total = sum(r['contact_m2'] for r in rows)
    summ = dict(episodes=len(rows), contact_frames=total,
                rule=f'shares over the CBF updates nearest the M2 contact frames; threshold {HALF}; d_face '
                     f'{metrics.P.d_face} m; precedence ' + ' > '.join(ORDER),
                groups={g: dict(episodes=sum(r['group'] == g for r in rows),
                                contact_frames=sum(r['contact_m2'] for r in rows if r['group'] == g),
                                runs=sorted({r['run'] for r in rows if r['group'] == g})) for g in ORDER},
                robot_at_a_face_in_any_contact_update=sum(r['at_face'] > 0 for r in rows),
                twin_error_at_contact_cm=dict(median=float(np.median([r['twin_error_cm'] for r in rows])),
                                              min=min(r['twin_error_cm'] for r in rows),
                                              max=max(r['twin_error_cm'] for r in rows),
                                              above_margin=sum(r['twin_error_cm'] > 9.5 for r in rows),
                                              positive=sum(r['twin_error_cm'] > 0 for r in rows)),
                a2_strict_by_group={g: dict(Counter(r['a2_strict'] for r in rows if r['group'] == g)) for g in ORDER})
    (OUT / 'summary.json').write_text(json.dumps(summ, indent=1))
    write_provenance(OUT, step='walls run', params=dict(threshold=HALF, d_face=metrics.P.d_face, v_act=metrics.P.v_act),
                     inputs=[catalog.RESULTS / 'a2/episodes.csv'], runs=sorted({r['run'] for r in rows}))
    for r in rows:
        print(f"{r['run']:18s} ep {r['episode']:>2} M2 {r['contact_m2']:>3}  wall-block {r['wall_block']:.2f} "
              f"at-face {r['at_face']:.2f} guard {r['guard']:.2f} hand95 {r['hand_p95_cm_s']:5.1f}  "
              f"twin err {r['twin_error_cm']:5.1f} cm  {r['group']}")
    for g in ORDER:
        print(f"{g}: {summ['groups'][g]['episodes']} episodes, {summ['groups'][g]['contact_frames']} of {total} contact frames")
    te = summ['twin_error_at_contact_cm']
    print(f"twin minus real clearance at the contact frames: median {te['median']:.1f} cm ({te['min']} to {te['max']}); "
          f"positive in {te['positive']} of {len(rows)}, above the 9.5 cm margin in {te['above_margin']}")


def apply_step(_a):
    rows = {(r['run'], round(float(r['start']), 3)): r for r in csv.DictReader(open(OUT / 'contact_walls.csv'))}
    with open(FORM, newline='') as f:
        rd = csv.DictReader(f)
        fields, form = rd.fieldnames, list(rd)
    today, n = date.today().isoformat(), 0
    for row in form:
        if not row['interval_id'].startswith('seed_contact_') or row['review_status'] != 'log_seed':
            continue
        run = next(r for r in catalog.RUNS if f'{r.day}_fabric_run_{r.name}' == row['recording_id'])
        w = rows[(run.id, round(int(row['start_wall_ns']) / 1e9, 3))]
        row.update(
            review_status='reviewed', reviewer=f'operator rule (workspace walls), applied from logs {today}',
            workspace_limited=f"at contact: wall blocked the CBF correction in {float(w['wall_block']):.0%} of updates; "
                              f"a robot at its MoveIt box face in {float(w['at_face']):.0%} (Blue {float(w['blue_at_face']):.0%}, "
                              f"Silver {float(w['silver_at_face']):.0%}); faces {w['faces']}",
            feasibility_class=TEXT[w['group']],
            feasibility_evidence_level='log_consistent' if w['group'] != 'unresolved' else 'unknown',
            confirmed_contact=f"proxy only: {w['contact_m2']} M2 frames (no independent label)",
            review_evidence=f"results/paper/walls/contact_walls.csv (TF grips vs bridge.yaml box at the M2 contact frames); "
                            f"a2/episodes.csv strict class {w['a2_strict']}",
            review_notes=f"Twin error (concurrent): at the contact frames twin clearance {w['twin_at_contact_cm']} cm, "
                         f"real {w['real_at_contact_cm']} cm: the twin put the sheet {w['twin_error_cm']} cm further out "
                         f"(margin 9.5 cm). Hand p95 {w['hand_p95_cm_s']} cm/s."
                         + (' A blocked correction does not prove that no other motion existed.'
                            if w['group'] == 'wall_blocking' else ''))
        n += 1
    with open(FORM, 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=fields)
        wr.writeheader()
        wr.writerows(form)
    print(f'{n} seed_contact rows written ({FORM})')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='step', required=True)
    sub.add_parser('run').set_defaults(fn=run_step)
    sub.add_parser('apply').set_defaults(fn=apply_step)
    a = ap.parse_args()
    a.fn(a)


if __name__ == '__main__':
    main()
