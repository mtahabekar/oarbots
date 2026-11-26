#!/usr/bin/env python3
"""Moment-review forms (docs/fabric-moment-review-protocol.md). `fabric_run.sh paper review <step>`:

  seed    copy the four blank forms of the 25 Nov audit package (docs/GPT_updates/.../review/) to
          experiments/hardware/review/ and pre-fill what the logs establish, every pre-filled value marked
          review_status/inventory_status = log_seed (to confirm or correct; never a final label):
            run_inventory.csv        catalogue status, intended condition and exclusion reason (73 catalogued folders);
                                     the 17 folders outside the catalogue marked as development recordings (18-20 Nov
                                     morning, before the paper's twin configuration)
            interval_review.csv      the per-recording coverage rows of the audit, plus seed intervals: grasp-slip
                                     candidates (a6/slip_candidates.csv; geometric evidence) and the 29 episodes with
                                     depth inside the box (a2/episodes.csv; strict class, log_consistent evidence for
                                     relaxation with a guard/wall limit)
            calibration_case_review.csv  pre-fit mismatch and eligibility from a4/directional.json
            exclusion_ledger.csv     the catalogue's exclusions (whole-record, with their reasons)
          Refuses to overwrite a form that already exists (reviewer entries are kept): use --force only on a fresh copy.
  status  counts of reviewed / seeded / unreviewed rows per form
"""
import argparse
import csv
import json
import sys
from datetime import date
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402

PACKAGE = catalog.REPO / 'docs/GPT_updates/Fabric_Paper_Scientific_Audit_2026-11-25/review'
OUT = catalog.REPO / 'experiments/hardware/review'
FORMS = ('run_inventory.csv', 'interval_review.csv', 'exclusion_ledger.csv', 'calibration_case_review.csv')
SEED = 'log_seed'


def read(path):
    with open(path, newline='') as f:
        r = csv.DictReader(f)
        return list(r), list(r.fieldnames)


def write(path, rows, keys):
    keys = list(dict.fromkeys(list(keys) + [k for r in rows for k in r]))
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)


def recording_id(run):
    return f'{run.day}_fabric_run_{run.name}'


def seed(a):
    OUT.mkdir(parents=True, exist_ok=True)
    existing = [f for f in FORMS if (OUT / f).exists()]
    if existing and not a.force:
        sys.exit(f'{OUT} already has {existing}: reviewer entries would be lost (use --force only on a fresh copy)')
    today = date.today().isoformat()
    by_rec = {recording_id(r): r for r in catalog.RUNS}

    # run inventory
    inv, keys = read(PACKAGE / 'run_inventory.csv')
    for row in inv:
        r = by_rec.get(row['recording_id'])
        if r is None:
            row.update(inventory_status=SEED, inclusion_decision='outside_paper_scope_pending_confirmation',
                       decision_evidence='not in the frozen catalogue: development recording of 18-20 Nov morning, '
                                         'before the paper twin configuration (point grips, fitted stretch, 21 Nov)')
            continue
        row.update(intended_cbf='on' if r.cbf else 'off', intended_guard='on' if r.guard else 'off',
                   intended_twin=r.twin, intended_distortion=r.distortion or 'none', inventory_status=SEED,
                   catalogue_experiment=r.experiment, catalogue_obstacle=r.obstacle, catalogue_phase=r.phase,
                   inclusion_decision='exclude_whole_record_pending_confirmation' if r.excluded
                   else 'catalogue_kept_pending_interval_review',
                   decision_evidence=r.excluded or 'frozen catalogue (experiments/hardware/analysis/catalog.py)')
    write(OUT / 'run_inventory.csv', inv, keys + ['catalogue_experiment', 'catalogue_obstacle', 'catalogue_phase'])

    # exclusion ledger: the catalogue's whole-record exclusions
    led, lkeys = read(PACKAGE / 'exclusion_ledger.csv')
    for r in catalog.RUNS:
        if r.excluded:
            led.append(dict(recording_id=recording_id(r), affected_analysis='all (whole record)',
                            decision='exclude_pending_confirmation', reason_code='catalogue', evidence=r.excluded,
                            reviewer=SEED, review_date=today, threshold_or_rule='catalogue exclusion (frozen 25 Nov)',
                            sensitivity_group='inclusion_sensitivity' if r.experiment == 'E3' else ''))
    write(OUT / 'exclusion_ledger.csv', led, lkeys)

    # interval review: coverage rows + seeds
    iv, ikeys = read(PACKAGE / 'interval_review.csv')
    blank = {k: '' for k in ikeys}
    slips = list(csv.DictReader(open(catalog.RESULTS / 'a6/slip_candidates.csv'))) \
        if (catalog.RESULTS / 'a6/slip_candidates.csv').exists() else []
    for k, s in enumerate(slips):
        run = catalog.BY_ID[s['run']]
        t0 = float(s['onset_wall_s'])
        iv.append(dict(blank, recording_id=recording_id(run), interval_id=f'seed_slip_{k:03d}',
                       start_wall_ns=int(t0 * 1e9), end_wall_ns=int((t0 + float(s['duration_s'])) * 1e9),
                       time_basis='physical (grip measurement) time', review_status=SEED,
                       guard_runtime_enabled='off' if not run.guard else 'on', cbf_runtime_enabled='on',
                       grasp_topology='slip_candidate', slip_event='candidate',
                       span_excess=f"pair {s['pair']} +{s['peak_excess_cm']} cm over rest (> {s['delta_cm']} cm)",
                       review_evidence=f"a6/slip_candidates.csv: {s['evidence']}; onset {s['onset_after_first_deadman_s']} s "
                                       'after the first deadman press is the latest possible slip onset',
                       reviewer=SEED, review_notes='confirm in the overhead video which corner left the gripper and when'))
    eps = [e for e in csv.DictReader(open(catalog.RESULTS / 'a2/episodes.csv')) if float(e['contact_m2']) > 0]
    for k, e in enumerate(eps):
        run = catalog.BY_ID[e['run']]
        strict = e['primary_strict']
        iv.append(dict(blank, recording_id=recording_id(run), interval_id=f'seed_contact_{k:03d}',
                       start_wall_ns=int(float(e['start']) * 1e9), end_wall_ns=int(float(e['end']) * 1e9),
                       time_basis='depth capture time', review_status=SEED, cbf_runtime_enabled='on',
                       guard_runtime_enabled='on' if run.guard else 'off',
                       cbf_solver_status=f"relaxed in {float(e['m6']):.0%} of updates",
                       guard_binding=f"guard opposing the CBF in {float(e['m9']):.0%}",
                       workspace_limited=f"wall against the CBF in {float(e['m10c']):.0%}",
                       speed_or_rate_limited=f"CBF above the speed cap in {float(e['m24']):.0%}",
                       constraint_competition='yes' if strict == 'no_solution' else 'unknown',
                       feasibility_class=f'historical strict class: {strict} ({e["labels_strict"]})',
                       feasibility_evidence_level='log_consistent' if strict == 'no_solution' else 'unknown',
                       contact_proxy=f"{e['contact_m2']} M2 frames", confirmed_contact='unknown',
                       review_evidence=f"a2/episodes.csv; twin clearance min {100 * float(e['twin_min_m']):.1f} cm, "
                                       f"real min {100 * float(e['real_min_m']):.1f} cm (twin error contributes)",
                       reviewer=SEED, review_notes='operator: was the pull avoidable within workspace and span? '
                                                   'Check the video; keep twin error as a concurrent label'))
    write(OUT / 'interval_review.csv', iv, ikeys)

    # calibration cases
    cal, ckeys = read(PACKAGE / 'calibration_case_review.csv')
    dj = json.loads((catalog.RESULTS / 'a4/directional.json').read_text())
    for row in cal:
        d = dj.get(row['case']) or dj.get(row['distortion'])
        if not d:
            continue
        row.update(prefit_mismatch_evidence=f"E5 motion replays: D worse than R in {d['rms_tanh50_mm_D_worse_runs']}/"
                                            f"{d['runs']} runs (robust RMS D-R {d['rms_tanh50_mm_D_minus_R']:+.2f} mm, p95 "
                                            f"{d['p95_abs_mm_D_minus_R']:+.2f} mm, bias R/D/F {d['signed_bias_R_D_F_mm']} mm)"
                                            + (f"; still-hold cost start/fit/reference {d['hold_cost_start_mm']}/"
                                               f"{d['hold_cost_fit_mm']}/{d['hold_cost_ref_mm']} mm" if d.get('hold_param') else ''),
                   directional_eligibility=('eligible' if d['eligible'] else 'not_eligible') + '_' + SEED,
                   prefit_sensitivity_or_resolution=d['eligibility_rule'],
                   fit_outcome=f"mismatch removed: RMS {d['rms_tanh50_mm_mismatch_removed']}, p95 "
                               f"{d['p95_abs_mm_mismatch_removed']}, |bias| {d['abs_median_mm_mismatch_removed']}",
                   reviewer=SEED)
    write(OUT / 'calibration_case_review.csv', cal, ckeys)
    (OUT / 'README.md').write_text(
        '# Moment-review forms\n\nProtocol: [docs/fabric-moment-review-protocol.md](../../../docs/fabric-moment-review-protocol.md). '
        'Blank forms from the 25 Nov audit package, seeded by `fabric_run.sh paper review seed` '
        f'({today}). Every value marked `{SEED}` comes from the logs and awaits confirmation; blank or `unknown` means '
        'unknown, never healthy or disabled. Split the per-recording `unreviewed_coverage_*` rows at each transition; '
        'keep the seed rows as concurrent labels. Do not re-run `seed` over reviewed forms.\n')
    status(a)


def status(a):
    for f in FORMS:
        p = OUT / f
        if not p.exists():
            print(f'{f}: missing')
            continue
        rows, _ = read(p)
        col = 'review_status' if 'review_status' in rows[0] else 'inventory_status' if rows and 'inventory_status' in rows[0] \
            else 'reviewer'
        from collections import Counter
        print(f'{f}: {len(rows)} rows; ' + ', '.join(f'{k or "blank"} {v}' for k, v in Counter(r.get(col, '') for r in rows).items()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['seed', 'status'])
    ap.add_argument('--force', action='store_true')
    a = ap.parse_args()
    dict(seed=seed, status=status)[a.step](a)


if __name__ == '__main__':
    main()
