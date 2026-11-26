#!/usr/bin/env python3
"""Log-derived coverage of every closed-loop recording (moment review, docs/fabric-moment-review-protocol.md §2, §3, §8).
`fabric_run.sh paper coverage <step>`:

  run    On the CBF update grid (15 Hz, twin time = physical time of the grip measurements) of every catalogued
         recording (E3/E4/E5, the 20 Nov runs, warm-ups, shadow; excluded runs flagged), one boolean signal per axis:
           authority  deadman pressed (at the command's send time t + delay), commands enabled, commanding (M-commanded)
           input      grip-missing fault (the twin stops the arms; a hand coasts up to hand_coast_sec 1 s first),
                      the guard reporting "missing grips" (command zeroed), each hand absent from /fabric/hand_states
                      for more than HAND_AGE, each input camera (in the run's fusion or estimator topics; Silver's
                      wrist was not one on 21-22 Nov) silent for more than CAM_AGE
           cbf        acting (M5), relaxed (M6), asking above the 0.15 m/s cap (M24)
           guard      acting (M7, its own change), limited (M8), opposing the CBF (M9)
           workspace  each robot within d_face of a face of its MoveIt-swept box (M11, faces in `detail`), wall
                      clipped the command (M10), wall blocked the CBF's correction (M10c), wall blocked the guard's
                      correction (the guard caps the CBF output, corrects it and caps again, stretch.py: its correction
                      is final - cap(cbf_out); counted when the guard acted, M7)
           span       twin span at the reach clamp (M12), raw span beyond rest + 3 cm on any pair for >= 0.5 s (M25, stretch limit)
           outcome    depth inside the obstacle prism (M2), real / twin clearance below the margin, twin contact (M21)
         intervals.csv   every interval of every signal (gaps under MERGE_S merged; times from the first deadman press)
         signal_time.csv per run and signal: seconds, and share of the deadman-and-enabled window
         condition_time.csv  per run, one condition per update by the precedence below, with outcome seconds:
           deadman_released > commands_disabled > input_degraded > competing_limits (M6 with M9|M8|M10c) >
           cbf_relaxed > authority_limited (M10|M24) > guard_acting > cbf_acting > nominal;
           plus outside_twin_log = bag duration - logged time (setup before the twin started, after it stopped)
         condition_by_config.csv  the same pooled by configuration over kept runs (share of the commanded window)
  apply  Fill the `unreviewed_coverage_*` rows of experiments/hardware/review/interval_review.csv (status log_derived;
         rows a person reviewed are never touched): from the signals for the catalogued recordings, one run-level row
         from run_inventory.csv for the development recordings outside the catalogue. Intent is not in the logs: the
         lab log records conditions (CBF, guard, distortion), not that the guard-off runs were over-pulls.
Limits: a fused hand that coasts on stale camera data is not seen (source stamps are not cached); M25 does not date a
grip loss; the condition precedence is a publication choice, the per-signal table keeps the overlaps.
"""
import argparse
import csv
import gzip
import json
import sys
from datetime import date
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from a2_attribution import twin_contact_updates  # noqa: E402
from a6_guard import raw_spans  # noqa: E402
from config_check import guard_state, read_cell  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'coverage'
FORM = catalog.REPO / 'experiments/hardware/review/interval_review.csv'
INVENTORY = catalog.REPO / 'experiments/hardware/review/run_inventory.csv'
HAND_AGE = .3        # s: fused hand state older than this = absent (pipeline age p95 0.14 s, A8)
SPAN_DELTA = .03     # m beyond rest (A6 SLIP_DELTA)
SPAN_MIN_S = .5      # s, minimum duration (A6 SLIP_MIN_S)
CAM_AGE = 1.         # s: no message from a camera for longer = camera down (lab log camera dropouts)
MERGE_S = .2         # merge on-intervals separated by less than this
MAX_DT = .2          # an update stands for at most this long (longer = log gap)
CONDITIONS = ('deadman_released', 'commands_disabled', 'input_degraded', 'competing_limits', 'cbf_relaxed',
              'authority_limited', 'guard_acting', 'cbf_acting', 'nominal')
OUTCOMES = ('depth_in_box', 'real_below_margin', 'span_over_rest_3cm')


def recording_id(run):
    return f'{run.day}_fabric_run_{run.name}'


ACTIVITY = {'E3': 'collaborative transport', 'E4': 'collaborative transport', 'E5': 'collaborative transport',
            'E1': 'warm-up (robot excursions, spoken hand cues) and fit-apply',
            'bank': 'bank warm-up (21 Nov morning, development before the experiments)',
            'pre': 'closed-loop run of 20 Nov (nominal twin, 3 cm patch grips: across-days comparison)'}
OTHER = {'live_133341': 'shadow run, commands off (fitted stretch check, lab log 13:34)',
         'live_140423': 'full run with the virtual obstacle, safety on (lab log 13:57-14:10)'}


def config(run):
    """Configuration label from the run's own cell/ (checked against the catalogue by `paper config`)."""
    if run.experiment in ('E1', 'bank'):
        return f'{run.experiment} warm-up'
    cell = read_cell(run.folder)
    cbf = cell.get('yaml_cbf', 'on' if run.cbf else 'off')
    guard = cell.get('yaml_guard', 'on' if run.guard else 'off')
    return f"{run.experiment} CBF {cbf}, guard {guard}"


def hand_absent(run, t):
    """(N, 2) left, right: no fused hand state for that hand within HAND_AGE before t."""
    b = hwdata.bag(run)
    out = np.ones((len(t), 2), bool)
    for i in range(2):
        ht = np.sort(b['hands_t'][np.isfinite(b['hands'][:, i, 0])])
        if not len(ht):
            continue
        k = np.searchsorted(ht, t, side='right') - 1
        ok = k >= 0
        out[ok, i] = (t[ok] - ht[k[ok]]) > HAND_AGE
    return out


def span_over(run, t):
    grid, spans, _ = raw_spans(run)
    rest = hwdata.rest_lengths(run)
    exc = np.stack([spans[:, k] - rest[p] for k, p in enumerate(hwdata.PAIRS)], 1)
    over = np.nan_to_num(exc, nan=-1).max(1) > SPAN_DELTA
    for a, b in hwdata.intervals_from_bool(grid, over):     # as A6 M25: at least SPAN_MIN_S (glove spikes dropped)
        if b - a < SPAN_MIN_S:
            over[(grid >= a) & (grid < b)] = False
    i, ok = metrics.nearest(grid, t, .1)
    return ok & over[i]


def guard_blocked(run, u, c):
    """(N, 12 faces): the wall clipped a face the guard's own correction pushes toward, while the guard acted."""
    cap = float((hwdata.twin_cfg(run).get('stretch_guard') or {}).get('max_speed_mps', hwdata.boxes(run)[2]))
    co = np.nan_to_num(c['cbf_out'])
    target = co * np.minimum(1., cap / np.maximum(np.linalg.norm(co, axis=2, keepdims=True), 1e-12))
    dg = np.nan_to_num(c['final']) - target
    out = np.zeros_like(u['m10_faces'])
    for ri in range(2):
        for ai in range(3):
            hi, lo = (metrics.FACES.index(f"{'BS'[ri]}{'xyz'[ai]}{sg}") for sg in '+-')
            out[:, hi] = u['m10_faces'][:, hi] & (dg[:, ri, ai] > metrics.P.v_act / 2) & u['m7']
            out[:, lo] = u['m10_faces'][:, lo] & (dg[:, ri, ai] < -metrics.P.v_act / 2) & u['m7']
    return out


def input_cameras(run):
    """Topic prefixes of the cameras the run's hand fusion or estimator subscribed to (cell/ snapshot)."""
    def find(d, key):
        if isinstance(d, dict):
            for k, v in d.items():
                if k == key:
                    return v
                x = find(v, key)
                if x is not None:
                    return x
        return None
    topics = []
    for name in ('fusion.yaml', 'estimator.yaml'):
        f = run.folder / 'cell' / name
        if f.exists():
            topics += find(yaml.safe_load(f.read_text()), 'observation_topics') or []
    return topics


def camera_down(run, t):
    """Per input camera: no observation or glove message for CAM_AGE. A camera the run did not use (Silver's wrist on
    21-22 Nov: fusion and estimator read Blue's wrist and the overhead only) is never 'down'."""
    b = hwdata.bag(run)
    used = input_cameras(run)
    out = {}
    for cam, name in (('blue', 'blue_wrist'), ('nuc', 'overhead'), ('silver', 'silver_wrist')):
        if not any(tp.startswith(f'/{cam}/') or tp.startswith(f'/oarbot_{cam}/') for tp in used):
            out[name] = np.zeros(len(t), bool)
            continue
        ts = np.sort(np.concatenate([b.get(f'obs_{cam}_t', np.zeros(0)), b.get(f'gloves_{cam}_t', np.zeros(0))]))
        down = np.ones(len(t), bool)
        if len(ts):
            k = np.searchsorted(ts, t, side='right') - 1
            ok = k >= 0
            down[ok] = (t[ok] - ts[k[ok]]) > CAM_AGE
        out[name] = down
    return out


def guard_missing_grips(run, n):
    p = hwdata.data_file(run, 'twin.cbf.jsonl.gz', required=False) or hwdata.data_file(run, 'twin.cbf.jsonl')
    with (gzip.open(p, 'rt') if p.suffix == '.gz' else open(p)) as f:
        st = [((json.loads(line).get('stretch_guard') or {}).get('status') == 'missing grips') for line in f]
    return np.array(st[:n] + [False] * (n - len(st)), bool)


def signals(run):
    u = metrics.updates(run)
    c = hwdata.cbf(run)
    t = u['t']
    margin = hwdata.margin(run)
    dm = hwdata.in_intervals(t + hwdata.delay_sec(run), hwdata.deadman_intervals(run))
    ha = hand_absent(run, t)
    faces = u['m11_faces']
    gb = guard_blocked(run, u, c)
    cam = camera_down(run, t)
    sig = {
        ('authority', 'deadman_pressed'): dm, ('authority', 'commands_enabled'): c['enabled'].astype(bool),
        ('authority', 'commanding'): u['commanded'],
        ('input', 'grip_missing_fault'): u['missing'], ('input', 'hand_left_absent'): ha[:, 0],
        ('input', 'hand_right_absent'): ha[:, 1], ('input', 'guard_missing_grips'): guard_missing_grips(run, len(t)),
        ('input', 'blue_wrist_camera_down'): cam['blue_wrist'], ('input', 'overhead_camera_down'): cam['overhead'],
        ('input', 'silver_wrist_camera_down'): cam['silver_wrist'],
        ('cbf', 'cbf_acting'): u['m5'], ('cbf', 'cbf_relaxed'): u['m6'], ('cbf', 'cbf_above_speed_cap'): u['m24'],
        ('guard', 'guard_acting'): u['m7'], ('guard', 'guard_limited'): u['m8'], ('guard', 'guard_opposing_cbf'): u['m9'],
        ('workspace', 'blue_at_box_face'): faces[:, :6].any(1), ('workspace', 'silver_at_box_face'): faces[:, 6:].any(1),
        ('workspace', 'wall_clipped_command'): u['m10'], ('workspace', 'wall_blocked_cbf'): u['m10c'],
        ('workspace', 'wall_blocked_guard'): gb.any(1),
        ('span', 'twin_span_at_reach_clamp'): u['m12'], ('span', 'span_over_rest_3cm'): span_over(run, t),
        ('outcome', 'depth_in_box'): np.nan_to_num(u['inside_n']) >= 3,
        ('outcome', 'real_below_margin'): np.nan_to_num(u['real_clear'], nan=np.inf) < margin,
        ('outcome', 'twin_below_margin'): np.nan_to_num(u['twin_clear'], nan=np.inf) < margin,
        ('outcome', 'twin_contact'): twin_contact_updates(run, t),
    }
    details = {'blue_at_box_face': faces, 'silver_at_box_face': faces, 'wall_clipped_command': u['m10_faces'],
               'wall_blocked_cbf': u['m10c_faces'], 'wall_blocked_guard': gb}
    dt = np.minimum(np.diff(t, append=t[-1] + np.median(np.diff(t))), MAX_DT)
    return t, dt, {k: np.asarray(v, bool) for k, v in sig.items()}, details


def intervals(t, dt, on):
    idx = np.flatnonzero(on)
    if not len(idx):
        return []
    out, s, e = [], idx[0], idx[0]
    for i in idx[1:]:
        if t[i] - (t[e] + dt[e]) < MERGE_S:
            e = i
        else:
            out.append((s, e))
            s = e = i
    out.append((s, e))
    return out


def primary(s):
    g = lambda k: next(v for (grp, name), v in s.items() if name == k)  # noqa: E731
    conds = [~g('deadman_pressed'), ~g('commands_enabled'),
             g('grip_missing_fault') | g('guard_missing_grips') | g('hand_left_absent') | g('hand_right_absent'),
             g('cbf_relaxed') & (g('guard_opposing_cbf') | g('guard_limited') | g('wall_blocked_cbf')),
             g('cbf_relaxed'), g('wall_clipped_command') | g('cbf_above_speed_cap'), g('guard_acting'), g('cbf_acting')]
    return np.select(conds, CONDITIONS[:-1], default='nominal')


def inventory():
    return {r['recording_id']: r for r in csv.DictReader(open(INVENTORY))}


def one(run, inv):
    t, dt, s, details = signals(run)
    t0 = hwdata.deadman_intervals(run)[0][0] - hwdata.delay_sec(run) if hwdata.deadman_intervals(run) else t[0]
    window = s[('authority', 'deadman_pressed')] & s[('authority', 'commands_enabled')]
    base = dict(run=run.id, recording_id=recording_id(run), label=run.label, config=config(run), kept=not run.excluded)
    ivs, sig_rows = [], []
    for (grp, name), on in s.items():
        for a, b in intervals(t, dt, on):
            d = ''
            if name in details:
                m = details[name][a:b + 1]
                rows = slice(0, 6) if name.startswith('blue') else slice(6, 12) if name.startswith('silver') else slice(0, 12)
                d = '|'.join(metrics.FACES[rows][i] for i in np.flatnonzero(m[:, rows].any(0)))
            ivs.append(dict(base, group=grp, signal=name, start_s=round(t[a] - t0, 2), end_s=round(t[b] + dt[b] - t0, 2),
                            duration_s=round(float(t[b] + dt[b] - t[a]), 2), start_epoch_s=round(float(t[a]), 3),
                            detail=d))
        sig_rows.append(dict(base, group=grp, signal=name, seconds=round(float(dt[on].sum()), 2),
                             window_seconds=round(float(dt[on & window].sum()), 2),
                             share_of_window=round(float(dt[on & window].sum() / max(dt[window].sum(), 1e-9)), 4)))
    cond = primary(s)
    rec = inv.get(recording_id(run), {})
    bag_s = float(rec['bag_duration_s']) if rec.get('bag_duration_s') else np.nan
    cond_rows = [dict(base, condition='outside_twin_log', seconds=round(max(bag_s - float(dt.sum()), 0.), 2)
                      if np.isfinite(bag_s) else '', **{o: '' for o in OUTCOMES})]
    for k in CONDITIONS:
        m = cond == k
        cond_rows.append(dict(base, condition=k, seconds=round(float(dt[m].sum()), 2),
                              **{o: round(float(dt[m & s[('outcome', o)] if o != 'span_over_rest_3cm'
                                                  else m & s[('span', o)]].sum()), 2) for o in OUTCOMES}))
    return ivs, sig_rows, cond_rows


def write_csv(path, rows):
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader()
        w.writerows(rows)


def run_step(_a):
    OUT.mkdir(parents=True, exist_ok=True)
    inv = inventory()
    runs = list(catalog.RUNS)
    ivs, sigs, conds, failed = [], [], [], []
    for run in runs:
        try:
            a, b, c = one(run, inv)
        except Exception as e:  # noqa: BLE001  (report and continue: one broken recording must not hide the rest)
            failed.append((run.id, repr(e)))
            continue
        ivs += a
        sigs += b
        conds += c
        print(f'{run.id}: {len(a)} intervals')
    write_csv(OUT / 'intervals.csv', ivs)
    write_csv(OUT / 'signal_time.csv', sigs)
    write_csv(OUT / 'condition_time.csv', conds)
    pooled = []
    kept = [r for r in conds if r['kept']]
    for cfg in sorted({r['config'] for r in kept}):
        rows = [r for r in kept if r['config'] == cfg]
        win = sum(r['seconds'] for r in rows if r['condition'] not in ('outside_twin_log', 'deadman_released',
                                                                         'commands_disabled'))
        for k in ('outside_twin_log',) + CONDITIONS:
            sel = [r for r in rows if r['condition'] == k]
            sec = sum(float(r['seconds'] or 0) for r in sel)
            pooled.append(dict(config=cfg, runs=len({r['run'] for r in rows}), condition=k, seconds=round(sec, 1),
                               share_of_commanded_window=round(sec / win, 4) if k not in (
                                   'outside_twin_log', 'deadman_released', 'commands_disabled') and win else '',
                               **{o: round(sum(float(r[o] or 0) for r in sel), 1) for o in OUTCOMES}))
    write_csv(OUT / 'condition_by_config.csv', pooled)
    (OUT / 'summary.json').write_text(json.dumps(dict(
        runs=len(runs) - len(failed), failed=failed, intervals=len(ivs), hand_age_s=HAND_AGE, span_delta_m=SPAN_DELTA,
        merge_s=MERGE_S, max_dt_s=MAX_DT, precedence=list(CONDITIONS)), indent=1))
    write_provenance(OUT, step='coverage run', params=dict(hand_age=HAND_AGE, span_delta=SPAN_DELTA, span_min_s=SPAN_MIN_S, merge_s=MERGE_S,
                                                          max_dt=MAX_DT, v_act=metrics.P.v_act, d_face=metrics.P.d_face),
                     inputs=[INVENTORY], runs=[r for r in runs if r.id not in dict(failed)])
    print(f'{len(runs) - len(failed)} runs, {len(ivs)} intervals; failed: {failed or "none"}')
    for r in pooled:
        if r['share_of_commanded_window'] != '':
            print(f"{r['config']:26s} {r['condition']:18s} {r['share_of_commanded_window']:7.1%}  depth-in-box "
                  f"{r['depth_in_box']:6.1f} s")


def keep(row, orig):
    """A row a person reviewed keeps every value it had; log-derived values fill only its blank or unknown fields."""
    if orig is None:
        return
    for k, v in orig.items():
        if v not in ('', 'unknown'):
            row[k] = v
        elif k == 'review_notes':
            row[k] = v


def apply_step(_a):
    sig, cond = {}, {}
    for r in csv.DictReader(open(OUT / 'signal_time.csv')):
        sig.setdefault(r['recording_id'], {})[r['signal']] = r
    for r in csv.DictReader(open(OUT / 'condition_time.csv')):
        cond.setdefault(r['recording_id'], {})[r['condition']] = r
    failed = dict(json.loads((OUT / 'summary.json').read_text())['failed'])
    inv = inventory()
    with open(FORM, newline='') as f:
        rd = csv.DictReader(f)
        fields, form = rd.fieldnames, list(rd)
    today, n, single = date.today().isoformat(), 0, 0
    runs = {recording_id(r): r for r in catalog.RUNS}
    for row in form:
        rid = row['recording_id']
        if not row['interval_id'].startswith('unreviewed_coverage_'):
            continue
        orig = dict(row) if row['review_status'] not in ('unreviewed', 'log_derived') else None
        row.update(review_status='log_derived', reviewer=f'log_derived {today}')
        if rid not in sig:
            single += 1
            run, rec = runs.get(rid), inv.get(rid, {})
            row.update(
                data_integrity=(f"bag {rec.get('bag_metadata_count') or 0} metadata file(s), {rec.get('bag_duration_s') or '?'} s; "
                                f"twin {rec.get('twin_recorded')}, depth {rec.get('depth_recorded')}, estimate "
                                f"{rec.get('estimate_recorded')}") + (f'; coverage failed: {failed[run.id]}' if run and
                                                                      run.id in failed else ''),
                activity=(ACTIVITY.get(run.experiment, OTHER.get(run.name, run.label)) if run else
                          'development recording of 18-20 Nov morning, before the paper configuration (outside the '
                          'catalogue)'),
                review_evidence='experiments/hardware/review/run_inventory.csv',
                review_notes='One run-level row: no signals computed for this recording.'
                             + ('' if run else ' Outside the paper scope pending confirmation (run_inventory).'))
            n += 1
            keep(row, orig)
            continue
        run, s, c = runs[rid], sig[rid], cond[rid]
        w = lambda k: float(s[k]['share_of_window'])  # noqa: E731
        sec = lambda k: float(s[k]['seconds'])  # noqa: E731
        ws = lambda k: float(s[k]['window_seconds'])  # noqa: E731
        window = sum(float(c[k]['seconds']) for k in CONDITIONS[2:])
        act = OTHER.get(run.name) or ACTIVITY.get(run.experiment, run.label)
        if run.experiment in ('E3', 'E4', 'E5'):
            act += f' ({run.label})'
        if run.experiment == 'E4' and not run.guard:
            act = ('guard-off run: deliberate over-pull per the operator (25 Nov); the lab log records only the '
                   'condition (GUARD=off)')
        row.update(
            data_integrity=(f'catalogue exclusion: {run.excluded}' if run.excluded else 'valid (catalogued)')
                           + f"; cameras down (> {CAM_AGE:.0f} s) in the window: Blue wrist {w('blue_wrist_camera_down'):.0%}, "
                             f"overhead {w('overhead_camera_down'):.0%}, Silver wrist {w('silver_wrist_camera_down'):.0%}",
            activity=act + f"; deadman pressed {sec('deadman_pressed'):.0f} s, commands window {window:.0f} s",
            calibration_state=f"twin {run.twin}" + (f", distortion {run.distortion}" if run.distortion != 'none' else '')
                              + (f", phase {run.phase}" if run.phase else '') + (f", fit {run.fit}" if run.fit else ''),
            cbf_runtime_enabled=c['nominal']['config'].split('CBF ')[1].split(',')[0] if 'CBF ' in c['nominal']['config']
                                else 'see activity',
            guard_runtime_enabled=c['nominal']['config'].split('guard ')[1] if 'guard ' in c['nominal']['config']
                                  else 'see activity',
            cbf_intervening=f"acting {w('cbf_acting'):.0%} of the window",
            cbf_solver_status=f"relaxed {w('cbf_relaxed'):.0%}",
            guard_binding=f"acting {w('guard_acting'):.0%}, limited {w('guard_limited'):.0%}, opposing the CBF "
                          f"{w('guard_opposing_cbf'):.0%}",
            deadman=f"pressed {sec('deadman_pressed'):.0f} s of the twin log",
            command_enabled=f"enabled {sec('commands_enabled'):.0f} s; grip-missing fault {w('grip_missing_fault'):.1%}, "
                            f"guard missing grips {w('guard_missing_grips'):.1%}",
            hand_tracking_left=f"absent > {HAND_AGE} s in {w('hand_left_absent'):.1%} of the window",
            hand_tracking_right=f"absent > {HAND_AGE} s in {w('hand_right_absent'):.1%} of the window",
            workspace_limited=f"at a box face: Blue {w('blue_at_box_face'):.0%}, Silver {w('silver_at_box_face'):.0%}; "
                              f"wall clipped the command {w('wall_clipped_command'):.0%}, blocked the CBF "
                              f"{w('wall_blocked_cbf'):.0%}, blocked the guard {w('wall_blocked_guard'):.0%}",
            speed_or_rate_limited=f"CBF above the speed cap {w('cbf_above_speed_cap'):.0%}",
            constraint_competition=f"competing limits {float(c['competing_limits']['seconds']) / max(window, 1e-9):.0%} "
                                   'of the window (condition precedence)',
            contact_proxy=f"depth in box {ws('depth_in_box'):.1f} s in the commanded window "
                          f"({sec('depth_in_box'):.1f} s in the whole twin log)",
            span_excess=f"span over rest + 3 cm for >= 0.5 s: {ws('span_over_rest_3cm'):.1f} s in the commanded window "
                        f"({sec('span_over_rest_3cm'):.1f} s in the whole twin log)",
            review_evidence='results/paper/coverage/intervals.csv (per-signal intervals), signal_time.csv, '
                            'condition_time.csv',
            review_notes='Log-derived, whole recording; the intervals of every signal are in coverage/intervals.csv '
                         '(not split here). Intent beyond the run configuration is not in the logs.')
        n += 1
        keep(row, orig)
    with open(FORM, 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=fields)
        wr.writeheader()
        wr.writerows(form)
    print(f'{n} coverage rows written ({single} run-level only) ({FORM})')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='step', required=True)
    sub.add_parser('run').set_defaults(fn=run_step)
    sub.add_parser('apply').set_defaults(fn=apply_step)
    a = ap.parse_args()
    a.fn(a)


if __name__ == '__main__':
    main()
