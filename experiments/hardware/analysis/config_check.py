#!/usr/bin/env python3
"""Intended vs recorded vs runtime configuration of every 21-22 Nov run (moment review §3 "Module configuration:
actual runtime state; keep the intended configuration separately"). `fabric_run.sh paper config run`:

  For every catalogued run of 21-22 Nov, side by side:
    catalogue      experiment, CBF, guard, distortion, phase, fit, exclusion (catalog.py, frozen 25 Nov)
    condition.txt  what `fabric_run.sh go` was asked for (TWIN, CBF, GUARD, DISTORT)
    cell/          the twin.yaml the run used (cbf.controller 'none' = CBF off, stretch_guard.enabled, sheet stretch and
                   bend, the "# Run condition" header) and fusion.yaml's hand grip z offsets
    runtime        from twin.cbf.jsonl: share of commanded-window updates with the guard on, and with the CBF changing
                   the command (M5)
    lab log        the 21 Nov lab log lines naming the run (line numbers), the condition and phase they file it under,
                   and the fitted values the log records for each E5 group (LAB_VALUES)
  Mismatch rules: catalogue vs condition.txt vs twin.yaml for CBF and guard; runtime guard on in a guard-off run or off
  in a guard-on run; CBF changing the command in a CBF-off run; material and hand offsets against LAB_VALUES; lab-log
  filing against the catalogue.
Outputs: results/paper/config/runs.csv, mismatches.csv, summary.json, provenance.
"""
import csv
import gzip
import json
import re
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
import metrics  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'config'
LAB = catalog.REPO / 'experiments/hardware/sessions/2026-11-21_lab_log.md'
E1 = dict(stretch=1230.9, bend=1.4e-5, hand_z=(-0.0809, -0.0873))            # E1 fit (lab log 438, 489)
LAB_VALUES = {   # (distortion, phase): values the lab log records (line), checked against each run's cell/
    ('none', ''): dict(E1, line=438),
    ('D1', 'before'): dict(stretch=984.7, bend=1.4e-5, hand_z=E1['hand_z'], line=479),
    ('D1', 'after'): dict(stretch=1046.6, bend=7.66e-6, line=479),
    ('D5', 'before'): dict(stretch=1230.9, bend=4.2e-4, hand_z=E1['hand_z'], line=484),
    ('D5', 'after'): dict(stretch=1080.5, bend=7.86e-6, line=484),
    ('D3', 'before'): dict(stretch=1230.9, bend=1.4e-5, hand_z=(-0.0509, -0.0573), line=489),
    ('D3', 'after'): dict(stretch=3959.0, bend=1.4e-5, hand_z=(-0.0522, -0.0564), line=489),
    ('combined', 'before'): dict(stretch=984.7, bend=4.2e-4, hand_z=(-0.0509, -0.0573), line=498),
    ('combined', 'after'): dict(stretch=1166.8, bend=4.2e-4, hand_z=(-0.0554, -0.0557), line=498),
}
CONDITION_WORDS = ('CBF on', 'CBF off', 'GUARD=off', 'guard on', 'Excluded', 'no motion', 'before', 'after', 'Before',
                   'deleted')


def read_condition(folder):
    p = folder / 'condition.txt'
    if not p.exists():
        return {}
    return dict(line.strip().split('=', 1) for line in p.read_text().splitlines() if '=' in line)


def read_cell(folder):
    out = {}
    tp, fp = folder / 'cell/twin.yaml', folder / 'cell/fusion.yaml'
    if tp.exists():
        first = tp.read_text().splitlines()[0]
        t = yaml.safe_load(tp.read_text())
        cbf = t.get('cbf') or {}
        out.update(yaml_header=first[len('# Run condition: '):] if first.startswith('# Run condition') else '',
                   yaml_cbf='off' if cbf.get('controller') == 'none' or not cbf.get('enabled', True) else 'on',
                   yaml_guard='on' if (t.get('stretch_guard') or {}).get('enabled') else 'off',
                   stretch=float(t['sheet']['stretch'][0]), bend=float(t['sheet']['bend'][0]))
    if fp.exists():
        f = yaml.safe_load(fp.read_text())
        off = f['/**']['ros__parameters'].get('world_grip_offset_m')
        if off:
            out.update(hand_z_left=float(off[2]), hand_z_right=float(off[5]))
    return out


def runtime(run):
    if not (hwdata.data_file(run, 'twin.cbf.jsonl.gz', required=False) or hwdata.data_file(run, 'twin.cbf.jsonl',
                                                                                        required=False)):
        return {}
    u = metrics.updates(run)
    w = u['window']
    if not w.any():
        return dict(runtime_window_updates=0)
    p = hwdata.data_file(run, 'twin.cbf.jsonl.gz', required=False) or hwdata.data_file(run, 'twin.cbf.jsonl')
    with (gzip.open(p, 'rt') if p.suffix == '.gz' else open(p)) as f:
        state = [guard_state(json.loads(line).get('stretch_guard')) for line in f]
    state = np.array(state)[w]
    return dict(runtime_window_updates=int(w.sum()), runtime_guard_enabled=round(float(np.mean(state == 'enabled')), 3),
                runtime_guard_disabled=round(float(np.mean(state == 'disabled')), 3),
                runtime_guard_not_run=round(float(np.mean(state == 'not_run')), 3),
                runtime_cbf_changing=round(float(np.mean(u['m5'][w])), 3))


def guard_state(g):
    """enabled / disabled from the guard's own record; not_run when it reports no 'enabled' (missing grips)."""
    if not g or 'enabled' not in g:
        return 'not_run'
    return 'enabled' if g['enabled'] else 'disabled'


def bullets(lines):
    """[(first line number, text)]: each '- ' bullet joined with its indented continuation lines (lists wrap)."""
    out = []
    for i, line in enumerate(lines, 1):
        if line.startswith('  ') and out and line.strip():
            out[-1] = (out[-1][0], out[-1][1] + ' ' + line.strip())
        else:
            out.append((i, line))
    return out


E5_WARMUP = {'D1': 'warmup_1_1_221450', 'D5': 'warmup_1_1_225425', 'D3': 'warmup_1_1_233926',
             'combined': 'warmup_1_1_004604'}     # lab log 479, 484, 489, 498


def clock(run):
    """Seconds from 21 Nov 00:00 of the run's start (folder name HHMMSS)."""
    hms = run.name.split('_')[-1]
    return (run.day == '2026-11-22') * 86400 + int(hms[:2]) * 3600 + int(hms[2:4]) * 60 + int(hms[4:])


def lab_lines(name, lines):
    key = name.split('_')[-1]
    hits = []
    for i, line in bullets(lines):
        m = [mm.start() for mm in re.finditer(key, line)]
        if not m:
            continue
        before = line[:m[0]]
        word = max(((before.rfind(w), w) for w in CONDITION_WORDS if before.rfind(w) >= 0), default=(-1, ''))[1]
        if re.match(r'[^,;]{0,4}no motion', line[m[0] + len(key):]):      # "(183749: no motion)"
            word = 'no motion'
        hits.append((i, word))
    return hits


def expected(run):
    if run.experiment in ('E3', 'E4'):
        return LAB_VALUES[('none', '')]
    if run.experiment == 'E5':
        return LAB_VALUES.get((run.distortion, run.phase))
    return None


def check(run, r):
    bad = []
    on = lambda b: 'on' if b else 'off'  # noqa: E731
    if r.get('cond_CBF') and r['cond_CBF'] != on(run.cbf):
        bad.append(f"condition.txt CBF={r['cond_CBF']} vs catalogue {on(run.cbf)}")
    if r.get('cond_GUARD') and r['cond_GUARD'] != on(run.guard):
        bad.append(f"condition.txt GUARD={r['cond_GUARD']} vs catalogue {on(run.guard)}")
    if r.get('yaml_cbf') and run.name.startswith('live_') and r['yaml_cbf'] != on(run.cbf) and 'shadow' not in run.excluded:
        bad.append(f"twin.yaml CBF {r['yaml_cbf']} vs catalogue {on(run.cbf)}")
    if r.get('yaml_guard') and run.name.startswith('live_') and r['yaml_guard'] != on(run.guard):
        bad.append(f"twin.yaml guard {r['yaml_guard']} vs catalogue {on(run.guard)}")
    if r.get('runtime_window_updates') and run.name.startswith('live_'):
        if not run.guard and r['runtime_guard_enabled'] > 0:
            bad.append(f"guard enabled in {r['runtime_guard_enabled']:.1%} of a guard-off run")
        if run.guard and r['runtime_guard_disabled'] > 0:
            bad.append(f"guard disabled in {r['runtime_guard_disabled']:.1%} of a guard-on run")
        if not run.cbf and r['runtime_cbf_changing'] > 0:
            bad.append(f"CBF changed the command in {r['runtime_cbf_changing']:.0%} of a CBF-off run")
    e = expected(run) if run.name.startswith('live_') else None
    if e and 'stretch' in r:
        for k in ('stretch', 'bend'):
            if not np.isclose(r[k], e[k], rtol=2e-3):
                bad.append(f"{k} {r[k]:g} vs lab log line {e['line']} {e[k]:g}")
        if 'hand_z' in e and 'hand_z_left' in r:
            got = (r['hand_z_left'], r['hand_z_right'])
            if not np.allclose(got, e['hand_z'], atol=6e-4):
                bad.append(f"hand grip z {got} vs lab log line {e['line']} {e['hand_z']}")
    words = {w for _, w in r['_lab']}
    if run.name.startswith('live_') and run.experiment in ('E3', 'E4'):
        want = {'E3': 'CBF on' if run.cbf else 'CBF off', 'E4': 'GUARD=off' if not run.guard else 'guard on'}[run.experiment]
        if run.excluded:
            want = 'Excluded' if 'restarted' in run.excluded or '88 s' in run.excluded else 'no motion' \
                if 'no motion' in run.excluded else want
        if want not in words:
            bad.append(f"lab log files it under {sorted(words) or 'nothing'}, catalogue {want}")
    if run.experiment == 'E5' and run.phase and run.name.startswith('live_'):
        w = catalog.BY_NAME[E5_WARMUP[run.distortion]]
        by_time = 'after' if clock(run) > clock(w) else 'before'
        r['phase_by_time'] = by_time
        if by_time != run.phase:
            bad.append(f"recorded {by_time} the {run.distortion} warm-up {w.name}, catalogue {run.phase}")
    return bad


def main():
    lines = LAB.read_text().splitlines()
    rows, mism = [], []
    for run in catalog.RUNS:
        if run.day not in ('2026-11-21', '2026-11-22'):
            continue
        cond = read_condition(run.folder)
        r = dict(run=run.id, experiment=run.experiment, label=run.label, excluded=run.excluded, cat_cbf=run.cbf,
                 cat_guard=run.guard, cat_distortion=run.distortion, cat_phase=run.phase, cat_fit=run.fit,
                 **{f'cond_{k}': v for k, v in cond.items()}, **read_cell(run.folder), **runtime(run))
        r['_lab'] = lab_lines(run.name, lines)
        r['lab_log'] = '; '.join(f'{i}:{w or "-"}' for i, w in r['_lab'])
        bad = check(run, r)
        r['mismatches'] = ' | '.join(bad)
        mism += [dict(run=run.id, label=run.label, mismatch=b) for b in bad]
        rows.append({k: v for k, v in r.items() if k != '_lab'})
    OUT.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    for name, data, fields in (('runs.csv', rows, keys), ('mismatches.csv', mism, ['run', 'label', 'mismatch'])):
        with open(OUT / name, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(data)
    (OUT / 'summary.json').write_text(json.dumps(dict(runs=len(rows), mismatches=len(mism),
                                                      runs_with_mismatch=len({m['run'] for m in mism}),
                                                      lab_values={' '.join(k).strip(): v for k, v in LAB_VALUES.items()}),
                                                 indent=1, default=str))
    write_provenance(OUT, step='config run', inputs=[LAB], runs=[r['run'] for r in rows])
    print(f'{len(rows)} runs; {len(mism)} mismatches in {len({m["run"] for m in mism})} runs')
    for m in mism:
        print(f"  {m['run']:18s} {m['label']:26s} {m['mismatch']}")


if __name__ == '__main__':
    if sys.argv[1:2] != ['run']:
        sys.exit('usage: fabric_run.sh paper config run')
    main()
