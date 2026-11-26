#!/usr/bin/env python3
"""A4. Warm-up evaluation by error and by parameters (docs/fabric-analysis-procedure.md §8 A4).
`fabric_run.sh paper a4 <step>`:

  params       step 1: recovered stretch, bending and hand heights per distortion against the reference cell
               (cell_before of the distortion folder) and the strip bending; also checks that the fitted cell's hand
               offsets equal the distorted cell's plus the fit's grip values (the basis of the paired replay)
  insample     step 2: grip- and stretch-stage costs start -> fitted (result.json) and the held-out hand-cue error
               (grip_check.json; `paper a5 gripcheck` makes them)
  asrun        step 3: twin - depth (M3), real - twin clearance (M4), contact proxy (M2) per E5 run from audit.json,
               before vs after each warm-up, with the time since the fit
  replay       steps 4-5, GPU: free-run replays of each run's recorded grips through several cells on the same window
               (the run's commanded period), scored on raw depth (fabric_twin.identify): E5 runs through the distorted
               (D), fitted (F) and reference (R) cells; E3 runs through the fitted (as run) and the 20 Nov nominal
               model; 20 Nov runs through their nominal model and the fitted one. Per run JSON in WORK/a4/replay
  sensitivity  step 6, GPU: local identifiability of hand height and stretch on the still hold of warmup_1_1_233926
               (D3) and warmup_1_1_155730 (E1), point grips, Blue wrist + overhead depth (the fit's cameras)
  report       paired differences per run, Wilcoxon signed-rank over runs, bootstrap interval; paired_replay.csv/.pdf
  directional  directional calibration review (audit of 25 Nov, docs/fabric-moment-review-protocol.md §7), CPU, from
               paired_replay.csv, parameters.csv and each warm-up's line-search tables: role of each distortion
               (material stretch / material bending / boundary nuisance / joint robustness); pre-fit mismatch D - R
               on the E5 motion runs and eligibility (the distorted cell scores worse than the reference in every
               paired run on robust RMS: a threshold-free sign criterion, fixed before looking at F); the share of
               the mismatch the fit removed (D - F) / (D - R); the still-hold cost at the start, the fitted and the
               reference value of the distorted parameter (does the fit's own objective point at the reference?).
               The four fits are four identification attempts; the 5-7 runs per fit are trajectories of one fit.
               directional.csv, directional.json

Cells: R = <distortion folder>/cell_before, D = <warm-up>/fit_apply/cell_before (the distorted cell the fit saw),
F = <distortion folder>/cell_at_restore. Grip offsets, in the fit's own terms (down/in/side per corner, m; down = -z):
R = 0, D = the distortion (hands +h: down_left = down_right = -h), F = D + the fit's grip values. A run recorded with
cell X replays through cell Y with offsets off(Y) - off(X) on its recorded grips, and Y's stretch and bending.
"""
import argparse
import csv
import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import catalog  # noqa: E402
import hwdata  # noqa: E402
from provenance import write_provenance  # noqa: E402

OUT = catalog.RESULTS / 'a4'
WORK = catalog.WORK / 'a4'
CORNERS = ('blue', 'silver', 'right', 'left')
GRIP_NAMES = [f'{k}_{c}' for c in CORNERS for k in ('down', 'in', 'side')]
STRIP_BEND = 1.4e-5
NOMINAL_20NOV = catalog.BY_NAME['live_113938'].folder / 'cell/twin.yaml'


# ------------------------------------------------------------------------------------------------ cells
def cell_files(d):
    """{'R': dir, 'D': dir, 'F': dir} for distortion d."""
    info = catalog.DISTORTIONS[d]
    folder = catalog.SESSIONS / info['folder']
    w = catalog.BY_NAME[info['warmup']]
    return dict(R=folder / 'cell_before', D=w.folder / 'fit_apply/cell_before', F=folder / 'cell_at_restore')


def material(cell_dir):
    s = yaml.safe_load((Path(cell_dir) / 'twin.yaml').read_text())['sheet']
    return float(s['stretch'][0]), float(s['bend'][0])


def hand_offsets(cell_dir):
    o = yaml.safe_load((Path(cell_dir) / 'fusion.yaml').read_text())
    # world_grip_offset_m sits under a node's ros__parameters; find it anywhere
    def find(x):
        if isinstance(x, dict):
            for k, v in x.items():
                if k == 'world_grip_offset_m':
                    return v
                r = find(v)
                if r is not None:
                    return r
        return None
    v = np.array(find(o), float)
    return dict(left=v[:3], right=v[3:])


def fit_grips(d):
    w = catalog.BY_NAME[catalog.DISTORTIONS[d]['warmup']]
    return json.loads((w.folder / 'fit_apply/result.json').read_text())['grips']['values']


def offsets(d):
    """Grip offsets of R, D, F in the fit's terms (dict name -> m)."""
    spec = dict(kv.split('=') for kv in catalog.DISTORTIONS[d]['spec'].split())
    h = float(spec.get('hands', 0.))
    zero = {n: 0. for n in GRIP_NAMES}
    dist = dict(zero, down_right=-h, down_left=-h)
    g = fit_grips(d)
    fitted = {n: dist[n] + g.get(n, 0.) for n in GRIP_NAMES}
    return dict(R=zero, D=dist, F=fitted)


def recorded_cell(run):
    return 'D' if run.phase == 'before' else 'F'


# ------------------------------------------------------------------------------------------------ step 1
def params(a):
    rows = []
    for d in catalog.DISTORTIONS:
        cells = cell_files(d)
        mat = {k: material(v) for k, v in cells.items()}
        hands = {k: hand_offsets(v) for k, v in cells.items()}
        g = fit_grips(d)
        row = dict(distortion=d, spec=catalog.DISTORTIONS[d]['spec'], warmup=catalog.DISTORTIONS[d]['warmup'])
        for k in 'RDF':
            row[f'stretch_{k}'] = mat[k][0]
            row[f'bend_{k}'] = mat[k][1]
            row[f'hand_z_left_{k}'] = round(float(hands[k]['left'][2]), 4)
            row[f'hand_z_right_{k}'] = round(float(hands[k]['right'][2]), 4)
        for p, i in (('stretch', 0), ('bend', 1)):
            dlog = math.log10(mat['D'][i] / mat['R'][i])
            flog = math.log10(mat['F'][i] / mat['R'][i])
            row[f'{p}_log10_D_vs_R'] = round(dlog, 3)
            row[f'{p}_log10_F_vs_R'] = round(flog, 3)
            row[f'{p}_recovered_share'] = round(1 - flog / dlog, 2) if abs(dlog) > 1e-6 else None
        row['bend_F_vs_strip_log10'] = round(math.log10(mat['F'][1] / STRIP_BEND), 3)
        for side in ('left', 'right'):
            dz = hands['D'][side][2] - hands['R'][side][2]
            fz = hands['F'][side][2] - hands['R'][side][2]
            row[f'hand_{side}_dz_D_cm'] = round(100 * dz, 2)
            row[f'hand_{side}_dz_F_cm'] = round(100 * fz, 2)
            row[f'hand_{side}_recovered_share'] = round(1 - fz / dz, 2) if abs(dz) > 1e-6 else None
            # check: F - D in world z equals minus the fit's down value for that hand
            row[f'check_{side}_FminusD_z_cm'] = round(100 * (hands['F'][side][2] - hands['D'][side][2]), 2)
            row[f'check_{side}_fit_minus_down_cm'] = round(-100 * g[f'down_{side}'], 2)
        rows.append(row)
    OUT.mkdir(parents=True, exist_ok=True)
    write_csv(OUT / 'parameters.csv', rows)
    for r in rows:
        print(f"{r['distortion']:9s} stretch log10 D {r['stretch_log10_D_vs_R']:+.3f} F {r['stretch_log10_F_vs_R']:+.3f} | "
              f"bend D {r['bend_log10_D_vs_R']:+.3f} F {r['bend_log10_F_vs_R']:+.3f} | hands dz D "
              f"{r['hand_left_dz_D_cm']:+.1f}/{r['hand_right_dz_D_cm']:+.1f} F {r['hand_left_dz_F_cm']:+.1f}/"
              f"{r['hand_right_dz_F_cm']:+.1f} cm | check F-D z {r['check_left_FminusD_z_cm']:+.2f} vs "
              f"{r['check_left_fit_minus_down_cm']:+.2f}, {r['check_right_FminusD_z_cm']:+.2f} vs {r['check_right_fit_minus_down_cm']:+.2f}")
    write_provenance(OUT, step='a4 params', params=dict(strip_bend=STRIP_BEND))


# ------------------------------------------------------------------------------------------------ step 2
def insample(a):
    rows = []
    for d, info in catalog.DISTORTIONS.items():
        w = catalog.BY_NAME[info['warmup']]
        r = json.loads((w.folder / 'fit_apply/result.json').read_text())
        gc = w.folder / 'fit_apply/grip_check.json'
        g = json.loads(gc.read_text()) if gc.exists() else {}
        wins = g.get('windows') or {}
        rows.append(dict(distortion=d, warmup=w.name, grip_start_mm=round(r['grips']['start_cost_mm'], 2),
                         grip_fitted_mm=round(r['grips']['cost_mm'], 2),
                         stretch_start_mm=round(r['stretch']['start_cost_mm'], 2),
                         stretch_fitted_mm=round(r['stretch']['cost_mm'], 2),
                         bend_start_mm=round((r.get('bend') or {}).get('start_cost_mm', float('nan')), 2),
                         bend_fitted_mm=round((r.get('bend') or {}).get('cost_mm', float('nan')), 2),
                         heldout_hands60_recorded_mm=(wins.get('hands:60') or {}).get('recorded (0)'),
                         heldout_hands60_fitted_mm=(wins.get('hands:60') or {}).get('fitted'),
                         still_recorded_mm=(wins.get('still:3') or {}).get('recorded (0)'),
                         still_fitted_mm=(wins.get('still:3') or {}).get('fitted')))
    write_csv(OUT / 'in_sample.csv', rows)
    for r in rows:
        print(r)
    write_provenance(OUT, step='a4 insample')


# ------------------------------------------------------------------------------------------------ step 3
def asrun(a):
    rows = []
    for r in catalog.select(experiment='E5'):
        au = json.loads((r.folder / 'audit.json').read_text())
        tv = au.get('twin_vs_depth', {})
        mv = au.get('clearance_moving', {})
        row = dict(run=r.id, distortion=r.distortion, phase=r.phase, fit=r.fit,
                   minutes_since_fit=round((r.start - catalog.fit_time(r.fit)) / 60, 1))
        for cam, name in (('0', 'blue'), ('1', 'overhead')):
            s = tv.get(cam) or {}
            for k in ('median_mm', 'mad_mm', 'p95_abs_mm', 'over_30mm'):
                row[f'm3_{name}_{k}'] = s.get(k)
        row.update(m4_median_m=mv.get('real_minus_twin_median_m'), m4_p5_m=mv.get('real_minus_twin_p5_m'),
                   real_p5_m=mv.get('real_p5_m'), m2_frames=mv.get('frames_with_depth_inside_prism'),
                   frames=mv.get('frames'), moving_seconds=mv.get('seconds'))
        rows.append(row)
    write_csv(OUT / 'as_run.csv', rows)
    print(f"{'run':18s} {'dist':9s} {'phase':7s} {'min':>6s} {'M3 blue':>8s} {'M3 over':>8s} {'M4 med':>7s} {'M2':>4s}")
    for x in rows:
        print(f"{x['run']:18s} {x['distortion']:9s} {x['phase']:7s} {x['minutes_since_fit']:6.1f} "
              f"{x['m3_blue_median_mm']!s:>8s} {x['m3_overhead_median_mm']!s:>8s} {x['m4_median_m']!s:>7s} {x['m2_frames']!s:>4s}")
    write_provenance(OUT, step='a4 asrun', runs=catalog.select(experiment='E5'))


# ------------------------------------------------------------------------------------------------ replay (GPU)
def replay_jobs(which):
    """[(run_id, [(hypothesis, twin.yaml, point_grips, self_collision, offsets dict)])]."""
    jobs = []
    if which in ('all', 'e5'):
        for r in catalog.select(experiment='E5'):
            cells, off = cell_files(r.distortion), offsets(r.distortion)
            rec = recorded_cell(r)
            hyps = []
            for k in 'DFR':
                hyps.append((k, str(cells[k] / 'twin.yaml'), True, False,
                             {n: off[k][n] - off[rec][n] for n in GRIP_NAMES}))
            jobs.append((r.id, hyps))
    if which in ('all', 'days'):
        zero = {n: 0. for n in GRIP_NAMES}
        fitted_yaml = catalog.SESSIONS / catalog.DISTORTIONS['D1']['folder'] / 'cell_before/twin.yaml'   # E1 fit (1230.9)
        for r in catalog.select(experiment='E3'):
            hyps = [('fitted', str(r.folder / 'cell/twin.yaml'), True, False, zero),
                    ('nominal_20nov', str(NOMINAL_20NOV), False, True, zero)]
            jobs.append((r.id, hyps))
        for r in catalog.select(experiment='pre'):
            hyps = [('nominal_20nov', str(r.folder / 'cell/twin.yaml'), False, True, zero),
                    ('fitted', str(fitted_yaml), True, False, zero)]
            jobs.append((r.id, hyps))
    return jobs


def commanded_window_ns(run):
    iv = hwdata.deadman_intervals(run)
    if not iv:
        return None
    return int(iv[0][0] * 1e9), int(iv[-1][1] * 1e9)


def replay_one(job, depth_every, points, out_dir=None, live_check=True):
    os.environ.setdefault('WARP_CACHE_PATH', '/tmp/oarbots-fabric-audit-gpu')
    sys.path.insert(0, str(catalog.REPO / 'src/fabric_twin'))
    from fabric_twin import identify as idf
    from fabric_twin.node import load_twin_config
    rid, hyps = job
    run = catalog.BY_ID[rid]
    out_path = Path(out_dir or WORK / 'replay') / f"{rid.replace('/', '_')}.json"
    done = json.loads(out_path.read_text()) if out_path.exists() else {}
    w = commanded_window_ns(run)
    tw = np.load(hwdata.data_file(run, 'twin.npz'))
    dep = np.load(hwdata.data_file(run, 'twin.depth.npz'))
    offs = np.r_[0, np.cumsum(dep['counts'])]
    allp = dep['points']
    plist = [allp[x:y] for x, y in zip(offs[:-1], offs[1:])]
    cns = tw['corners_ns']
    start, end = max(w[0], int(cns[0])), min(w[1], int(cns[-1]))
    window = idf.make_window(cns, tw['corners'], dep['stamps_ns'], plist, start, end, depth_every, points, 1.)
    result = dict(done, run=rid, window_s=[start / 1e9, end / 1e9], depth_frames=len(window.points))

    class Fwd(idf.Forward):
        self_collision = False

        def _batch(self, n, insets=None):
            insets = tuple(round(float(x), 4) for x in (insets or (0., 0., 0., 0.)))
            key = (insets, self.point_grips)
            if key not in self.models:
                self.models[key] = idf.SheetBatch(self.spec, 1, self.window.grips[0], self_collision=self.self_collision,
                                                  pins_uv=idf.grip_uv(self.spec, insets) if self.point_grips else None)
            return self.models[key]

    asrun_name = {'E5': recorded_cell(run), 'E3': 'fitted', 'pre': 'nominal_20nov'}.get(run.experiment)
    if live_check and 'live_match' not in done:
        # Check before any comparison (procedure A4): the free-run replay of the as-run cell against the live twin's
        # recorded positions (the live twin also had the estimate feedback; a free run does not).
        name, cfg, point, selfc, off = next(h for h in hyps if h[0] == asrun_name)
        spec = load_twin_config(Path(cfg))[0]
        f = Fwd(spec, window, GRIP_NAMES, point_grips=point)
        f.self_collision = selfc
        theta = np.array([[off[n] for n in GRIP_NAMES]])
        batch = f._batch(1, f._insets(theta[0]))
        spans = idf.grip_spans(spec, batch.pins_uv)
        first = f.grips(theta, 0, spans)
        batch.place(first, f.sag)
        for _ in range(f.settle):
            batch.step(first)
        live_t, live_q = tw['times_ns'], tw['positions']
        uv = tw['uv'].astype(float)
        n_side = int(round(np.sqrt(len(uv))))
        live_grid = np.lexsort((uv[:, 0], uv[:, 1])).reshape(n_side, n_side)
        dists = []
        for k in range(len(window.frame_ns)):
            batch.step(f.grips(theta, k, spans))
            if k % 15 or k < 60:
                continue
            j = int(np.argmin(np.abs(live_t - window.frame_ns[k])))
            if abs(int(live_t[j]) - int(window.frame_ns[k])) > 20e6:
                continue
            q = batch.positions()[0][batch.grid]
            if q.shape[:2] != live_grid.shape:
                break
            dists.append(np.linalg.norm(q - live_q[j].astype(float)[live_grid], axis=-1).ravel())
        if dists:
            d = np.concatenate(dists)
            result['live_match'] = dict(hypothesis=asrun_name, mean_mm=float(d.mean() * 1e3),
                                        p95_mm=float(np.percentile(d, 95) * 1e3), frames=len(dists))
            print(f"{rid} live match ({asrun_name}): mean {d.mean() * 1e3:.1f} mm, p95 {np.percentile(d, 95) * 1e3:.1f} mm",
                  flush=True)
    for name, cfg, point, selfc, off in hyps:
        if name in done and 'median_mm' in done[name]:
            continue
        spec = load_twin_config(Path(cfg))[0]
        f = Fwd(spec, window, GRIP_NAMES, point_grips=point)
        f.self_collision = selfc
        theta = np.array([[off[n] for n in GRIP_NAMES]])
        t0 = time.time()
        raw = f.raw(theta)[0]
        s = idf.summary(raw[None])[0]
        result[name] = dict(s, config=cfg, point_grips=point, self_collision=selfc,
                            offsets={k: round(v, 4) for k, v in off.items() if abs(v) > 1e-9},
                            stretch=spec.stretch[0], bend=spec.bend[0], seconds=round(time.time() - t0, 1))
        out_path.write_text(json.dumps(result, indent=1, default=float))
        print(f"{rid} {name}: median {s['median_mm']:+.1f} mm, MAD {s['mad_mm']:.1f}, p95 {s['p95_abs_mm']:.1f}, "
              f"over 30 mm {s['over_30mm']:.2f} ({time.time() - t0:.0f} s)", flush=True)
    return rid


def replay(a):
    (WORK / 'replay').mkdir(parents=True, exist_ok=True)
    jobs = replay_jobs(a.which)
    if a.runs:
        jobs = [j for j in jobs if any(x in j[0] for x in a.runs)]
    print(f'{len(jobs)} runs, {sum(len(h) for _, h in jobs)} replays, {a.workers} workers', flush=True)
    if a.workers <= 1:
        for j in jobs:
            replay_one(j, a.depth_every, a.points)
    else:
        with ProcessPoolExecutor(a.workers) as pool:
            for rid in pool.map(replay_one, jobs, [a.depth_every] * len(jobs), [a.points] * len(jobs)):
                pass
    write_provenance(WORK / 'replay', step='a4 replay', params=dict(which=a.which, depth_every=a.depth_every,
                     points=a.points, workers=a.workers))


# ------------------------------------------------------------------------------------------------ step 6 (GPU)
def sensitivity(a):
    sys.path.insert(0, str(catalog.REPO / 'src/fabric_twin'))
    sys.path.insert(0, str(catalog.REPO / 'scripts/hw'))
    from fabric_twin import identify as idf
    from fabric_twin.node import load_twin_config
    import identify_replay as ir
    out = {}
    for name in ('warmup_1_1_233926', 'warmup_1_1_155730'):
        run = catalog.BY_NAME[name]
        cfg = run.folder / 'fit_apply/cell_before/twin.yaml'
        spec = load_twin_config(cfg)[0]
        window = ir.load(run.folder, 'still:3', 2, 64, 1.)
        names = ['stretch', 'hand_down', 'bend']
        f = idf.Forward(spec, window, names, point_grips=True)
        res = idf.sensitivity(f, np.zeros(len(names)), noise_m=a.noise_mm / 1e3)
        out[name] = dict(res, config=str(cfg), window='still:3', names=names, noise_mm=a.noise_mm)
        print(name, json.dumps(res, default=float)[:800], flush=True)
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'd3_sensitivity.json').write_text(json.dumps(out, indent=1, default=float))
    write_provenance(OUT, step='a4 sensitivity', params=dict(noise_mm=a.noise_mm, window='still:3'))


# ------------------------------------------------------------------------------------------------ report
def wilcoxon(x):
    from scipy.stats import wilcoxon as w
    x = np.asarray(x, float)
    x = x[np.isfinite(x) & (x != 0)]
    if len(x) < 3:
        return None
    return float(w(x, method='exact' if len(x) <= 25 else 'auto').pvalue)


def boot_ci(x, n=10000, seed=0):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    if len(x) < 2:
        return [None, None]
    rng = np.random.default_rng(seed)
    m = np.median(rng.choice(x, (n, len(x))), axis=1)
    return [float(np.percentile(m, 2.5)), float(np.percentile(m, 97.5))]


def report(a):
    rows = []
    for p in sorted((WORK / 'replay').glob('*.json')):
        if p.name.startswith('provenance'):        # provenance.json and the per-step provenance_<step>.json
            continue
        d = json.loads(p.read_text())
        run = catalog.BY_ID[d['run']]
        base = dict(run=run.id, experiment=run.experiment, distortion=run.distortion, phase=run.phase,
                    obstacle=run.obstacle, cbf=run.cbf)
        for h, v in d.items():
            if isinstance(v, dict) and 'median_mm' in v:
                rows.append(dict(base, hypothesis=h, median_mm=round(v['median_mm'], 2), mad_mm=round(v['mad_mm'], 2),
                                 p95_abs_mm=round(v['p95_abs_mm'], 2), over_30mm=round(v['over_30mm'], 4),
                                 rms_tanh50_mm=round(v['rms_tanh50_mm'], 2), near_sheet=round(v['near_sheet'], 3)))
    write_csv(OUT / 'paired_replay.csv', rows)
    by = {}
    for r in rows:
        by.setdefault(r['run'], {})[r['hypothesis']] = r
    tests = {}

    def paired(label, runs, h1, h0, metric):
        diffs = [by[r][h1][metric] - by[r][h0][metric] for r in runs if h1 in by[r] and h0 in by[r]]
        absd = [abs(by[r][h1][metric]) - abs(by[r][h0][metric]) for r in runs if h1 in by[r] and h0 in by[r]] \
            if metric == 'median_mm' else diffs
        tests[label] = dict(n=len(diffs), metric=metric, compare=f'{h1} - {h0}',
                            median_diff=float(np.median(absd)) if diffs else None, ci95=boot_ci(absd),
                            improved=int(sum(x < 0 for x in absd)), wilcoxon_p=wilcoxon(absd),
                            note='median_mm compared as |median|' if metric == 'median_mm' else '')
    e5 = [r for r in by if catalog.BY_ID[r].experiment == 'E5']
    for metric in ('rms_tanh50_mm', 'median_mm', 'p95_abs_mm'):
        paired(f'E5 all: F vs D ({metric})', e5, 'F', 'D', metric)
        paired(f'E5 all: F vs R ({metric})', e5, 'F', 'R', metric)
        for d in catalog.DISTORTIONS:
            sel = [r for r in e5 if catalog.BY_ID[r].distortion == d]
            paired(f'E5 {d}: F vs D ({metric})', sel, 'F', 'D', metric)
        e3 = [r for r in by if catalog.BY_ID[r].experiment == 'E3']
        paired(f'E3: fitted vs nominal_20nov ({metric})', e3, 'fitted', 'nominal_20nov', metric)
        pre = [r for r in by if catalog.BY_ID[r].experiment == 'pre']
        paired(f'20 Nov: fitted vs nominal_20nov ({metric})', pre, 'fitted', 'nominal_20nov', metric)
    (OUT / 'paired_tests.json').write_text(json.dumps(tests, indent=1, default=float))
    for k, v in tests.items():
        if v['n']:
            print(f"{k:48s} n={v['n']:2d} median diff {v['median_diff']:+7.2f} CI {np.round(v['ci95'], 2).tolist()} "
                  f"improved {v['improved']}/{v['n']} p={v['wilcoxon_p']}")
    figure(rows)
    write_provenance(OUT, step='a4 report', inputs=sorted((WORK / 'replay').glob('*.json')))


ROLE = dict(D1=('material: stretch', 'stretch', 'twin more extensible than the reference (x0.8 effective stretch)'),
            D5=('material: bending', 'bend', 'twin stiffer in bending than the reference (x30): too little sag'),
            D3=('boundary nuisance: hand height', None, 'grip heights 3 cm off; separate robustness question'),
            combined=('joint robustness', None, 'stretch x0.8, bending x30 and hands 3 cm together'))


def _hold_cost(table, x):
    """Linear interpolation of a line-search table {log10 offset from the start: cost mm} at x."""
    k = np.array(sorted(float(v) for v in table))
    c = np.array([table[min(table, key=lambda q: abs(float(q) - v))] for v in k])
    return float(np.interp(x, k, c)) if k[0] <= x <= k[-1] else None


def directional(a):
    rows = list(csv.DictReader(open(OUT / 'paired_replay.csv')))
    par = {r['distortion']: r for r in csv.DictReader(open(OUT / 'parameters.csv'))}
    by = {}
    for r in rows:
        if r['experiment'] == 'E5':
            by.setdefault(r['distortion'], {}).setdefault(r['run'], {})[r['hypothesis']] = r
    out, summary = [], {}
    for d, (role, param, meaning) in ROLE.items():
        runs = by.get(d, {})
        res = dict(distortion=d, spec=catalog.DISTORTIONS[d]['spec'], role=role, meaning=meaning, fits=1, runs=len(runs))
        for k in ('rms_tanh50_mm', 'p95_abs_mm', 'median_mm'):
            dr = np.array([float(v['D'][k]) - float(v['R'][k]) for v in runs.values()])
            fd = np.array([float(v['F'][k]) - float(v['D'][k]) for v in runs.values()])
            fr = np.array([float(v['F'][k]) - float(v['R'][k]) for v in runs.values()])
            if k == 'median_mm':      # signed bias: compare magnitudes
                dr = np.array([abs(float(v['D'][k])) - abs(float(v['R'][k])) for v in runs.values()])
                fd = np.array([abs(float(v['F'][k])) - abs(float(v['D'][k])) for v in runs.values()])
                fr = np.array([abs(float(v['F'][k])) - abs(float(v['R'][k])) for v in runs.values()])
                k = 'abs_median_mm'
            res[f'{k}_D_minus_R'] = round(float(np.median(dr)), 2)
            res[f'{k}_D_worse_runs'] = int((dr > 0).sum())
            res[f'{k}_F_minus_D'] = round(float(np.median(fd)), 2)
            res[f'{k}_F_minus_R'] = round(float(np.median(fr)), 2)
            res[f'{k}_mismatch_removed'] = round(float(-np.median(fd) / np.median(dr)), 2) if np.median(dr) > 0 else None
        res['signed_bias_R_D_F_mm'] = [round(float(np.median([float(v[h]['median_mm']) for v in runs.values()])), 2)
                                       for h in ('R', 'D', 'F')]
        res['eligible'] = bool(runs) and res['rms_tanh50_mm_D_worse_runs'] == len(runs)
        res['eligibility_rule'] = 'D worse than R on robust RMS in every paired E5 run'
        if param:
            w = catalog.BY_NAME[catalog.DISTORTIONS[d]['warmup']]
            fit = json.loads((w.folder / 'fit_apply/result.json').read_text())
            stage = fit.get(param, {})
            table = next((h['table'] for h in stage.get('history', []) if 'table' in h), None)
            key_r, key_d = (('stretch_R', 'stretch_D') if param == 'stretch' else ('bend_R', 'bend_D'))
            x_ref = math.log10(float(par[d][key_r]) / float(par[d][key_d]))
            x_fit = float(stage.get('values', {}).get(param, np.nan))
            res.update(hold_param=param, hold_ref_log10_from_start=round(x_ref, 3), hold_fit_log10_from_start=round(x_fit, 3),
                       hold_cost_start_mm=round(float(stage.get('start_cost_mm', np.nan)), 2),
                       hold_cost_fit_mm=round(float(stage.get('cost_mm', np.nan)), 2),
                       hold_cost_ref_mm=round(_hold_cost(table, x_ref), 2) if table and _hold_cost(table, x_ref) else None,
                       hold_verdict=stage.get('verdict'), hold_interval_log10_from_start=stage.get('consistent_log10'))
            res['hold_objective_points_at_reference'] = (res['hold_cost_ref_mm'] is not None
                                                        and res['hold_cost_ref_mm'] < res['hold_cost_start_mm'])
        out.append(res)
        summary[d] = res
    write_csv(OUT / 'directional.csv', out)
    (OUT / 'directional.json').write_text(json.dumps(summary, indent=1))
    for r in out:
        print(f"{r['distortion']:8s} {r['role']:32s} eligible {r['eligible']!s:5s} (D worse in {r['rms_tanh50_mm_D_worse_runs']}"
              f"/{r['runs']}; D-R RMS {r['rms_tanh50_mm_D_minus_R']:+.2f}, p95 {r['p95_abs_mm_D_minus_R']:+.2f}, "
              f"|bias| {r['abs_median_mm_D_minus_R']:+.2f} mm)  removed: RMS {r['rms_tanh50_mm_mismatch_removed']}, "
              f"p95 {r['p95_abs_mm_mismatch_removed']}, |bias| {r['abs_median_mm_mismatch_removed']}; bias R/D/F "
              f"{r['signed_bias_R_D_F_mm']}" + (f"; hold cost start/fit/ref {r['hold_cost_start_mm']}/{r['hold_cost_fit_mm']}/"
                                                f"{r['hold_cost_ref_mm']} mm ({r['hold_verdict']})" if r.get('hold_param') else ''))
    write_provenance(OUT, step='a4 directional', inputs=[OUT / 'paired_replay.csv', OUT / 'parameters.csv'],
                     runs=[catalog.BY_NAME[i['warmup']] for i in catalog.DISTORTIONS.values()])


def figure(rows):
    sys.path.insert(0, str(catalog.REPO / 'experiments/sim_eval/analysis'))
    import plotstyle as ps
    import matplotlib.pyplot as plt
    ps.setup()
    e5 = [r for r in rows if r['experiment'] == 'E5']
    if not e5:
        return
    by = {}
    for r in e5:
        by.setdefault(r['run'], {})[r['hypothesis']] = r
    fig, axes = plt.subplots(1, 4, figsize=(ps.DOUBLE_COLUMN, 2.3), sharey=True)
    for ax, d in zip(axes, catalog.DISTORTIONS):
        runs = [k for k in by if catalog.BY_ID[k].distortion == d]
        for i, k in enumerate(sorted(runs)):
            v = [by[k].get(h, {}).get('rms_tanh50_mm', np.nan) for h in 'DFR']
            ph = catalog.BY_ID[k].phase
            ax.plot([0, 1, 2], v, color=ps.SERIES[0] if ph == 'before' else ps.SERIES[1], lw=.8,
                    marker='o' if ph == 'before' else 's', ms=3)
        ax.set_xticks([0, 1, 2], ['distorted', 'fitted', 'reference'])
        ax.set_title(f"{d} ({catalog.DISTORTIONS[d]['spec']})", fontsize=7)
    axes[0].set_ylabel('twin − depth, RMS (tanh 50 mm), mm')
    axes[-1].plot([], [], color=ps.SERIES[0], marker='o', label='run before warm-up')
    axes[-1].plot([], [], color=ps.SERIES[1], marker='s', label='run after warm-up')
    axes[-1].legend(loc='upper right')
    fig.tight_layout()
    for ext in ('pdf', 'png'):
        fig.savefig(OUT / f'paired_replay.{ext}', dpi=200)


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['params', 'insample', 'asrun', 'replay', 'sensitivity', 'report', 'directional'])
    ap.add_argument('--which', choices=['all', 'e5', 'days'], default='all')
    ap.add_argument('--runs', nargs='*', help='only runs whose id contains one of these')
    ap.add_argument('--workers', type=int, default=3)
    ap.add_argument('--depth-every', type=int, default=2)
    ap.add_argument('--points', type=int, default=64)
    ap.add_argument('--noise-mm', type=float, default=20.)
    a = ap.parse_args()
    dict(params=params, insample=insample, asrun=asrun, replay=replay, sensitivity=sensitivity, report=report,
         directional=directional)[a.step](a)


if __name__ == '__main__':
    main()
