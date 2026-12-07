"""Freeze the v8c evidence used by this figure collection. No experiments run.

This is the only script that needs access to the original external drive.
The figure generator itself uses only the resulting local data and assets.
"""
from pathlib import Path
import csv
import hashlib
import json
import shutil
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parents[1]
PAPER = Path('/media/taha/ExtermeLinux/paper/paper_claude/v8c')
WORK = Path('/media/taha/ExtermeLinux/claude-1000/-home-taha-ros2-colcon-ws-src-oarbots/figures_work')
DATA, ASSETS = ROOT / 'data', ROOT / 'assets'
DATA.mkdir(parents=True, exist_ok=True)
ASSETS.mkdir(parents=True, exist_ok=True)
sources = []


def register(src, dest=None, note=''):
    src = Path(src)
    sources.append(dict(source=str(src), sha256=hashlib.sha256(src.read_bytes()).hexdigest(),
                        local=str(dest.relative_to(ROOT)) if dest else None, note=note))


def copy(src, dest):
    shutil.copy2(src, dest)
    register(src, dest)


for name in ['matched', 'conflict_repeat', 'sim_v6', 'hardware_table', 'recorded_control',
             'filter_timing', 'observer_timing_replay', 'hardware_latency',
             'correction_summary', 'predictor_sim', 'hardware_calibration_directional',
             'constraint_active', 'claim_metrics_2026-11-26']:
    copy(PAPER / f'evidence/{name}.json', DATA / f'{name}.json')
for name in ['hands', 'recorded', 'soft', 'predictor', 'episodes']:
    copy(PAPER / f'viz/data/{name}.json', DATA / f'{name}.json')
for name in ['r2d_summary', 'r2_summary']:
    copy(PAPER / f'plot_data/{name}.json', DATA / f'{name}.json')
copy(PAPER / 'plot_data/encounter.npz', DATA / 'encounter.npz')
copy(PAPER / 'evidence/grasp_fit_hardware.csv', DATA / 'grasp_fit_hardware.csv')
for name in ['correction', 'withheld']:
    copy(REPO / f'experiments/hardware/results/paper/a7/{name}.csv', DATA / f'{name}.csv')
copy(REPO / 'experiments/figures/data/runtime.json', DATA / 'runtime.json')
for src in sorted((PAPER / 'plot_data/system_panels').glob('*.png')):
    copy(src, ASSETS / src.name)
for name in ['setup_photo.jpg', 'setup_rviz.jpg']:
    copy(PAPER / f'figures/user/{name}', ASSETS / name)

# Retain every time sample of both conflict runs. Repeats are repeated numerical
# executions of 25 motions, not 50 independently sampled motions.
variants = ['no_force_strain', 'dist_qp_00', 'equal_priority', 'clearance_first',
            'filter', 'force_only', 'strain_only', 'nominal', 'dist_qp_10', 'dist_qp_35']
out = {}
for variant in variants:
    rows = []
    for repeat in [0, 1]:
        for motion in range(25):
            folders = ['ablation', 'reserve'] if repeat == 0 else ['ablation_repeat']
            candidates = [WORK / f'mc_v6/{folder}/conflict_{motion:03d}_{variant}.npz' for folder in folders]
            files = [p for p in candidates if p.exists()]
            if not files:
                continue
            src = files[0]
            with np.load(src) as z:
                f, c = z['force'].max(1), 100 * z['min_distance']
                rows.append(dict(motion=motion, repeat=repeat, force=f.tolist(), clearance=c.tolist(),
                                 peak_force=float(f.max()), peak_extension=float(100*z['extension'].max()),
                                 peak_shear=float(z['shear'].max()), min_clearance=float(c.min())))
            register(src, note=f'conflict/{variant}/{repeat}/{motion}; full time series retained')
    out[variant] = rows
(DATA / 'conflict_trajectories.json').write_text(json.dumps(out, separators=(',', ':')))

# The geometry is recorded from a separate, fine-mesh rerun of conflict motion 3.
# Keep only the instants used; retain synchronized outputs from this same rerun.
scene = WORK / 'viz/scene_conflict_003.npz'
geometry = {}
with np.load(scene) as z:
    n = len(z['filter__q'])
    frames = [0, int(.42*(n-1)), int(.66*(n-1)), int(.80*(n-1)), n-1]
    geometry['frames'] = frames
    geometry['motion'] = z['motion']
    for variant in variants[:8]:
        if f'{variant}__q' not in z:
            continue
        geometry[f'{variant}__q'] = z[f'{variant}__q'][frames]
        for key in ['corners', 'force', 'ext', 'clear', 'command']:
            geometry[f'{variant}__{key}'] = z[f'{variant}__{key}'][np.array(frames)*3]
np.savez_compressed(DATA / 'conflict_geometry.npz', **geometry)
register(scene, DATA / 'conflict_geometry.npz', 'fine-mesh illustrative rerun; selected synchronized snapshots')
register(PAPER / 'main.tex', note='final manuscript; read only')
register(PAPER / 'PAPER_PREFERENCES.md', note='figure conventions and historical author preferences; read only')

(ROOT / 'sources.json').write_text(json.dumps(dict(
    manuscript=str(PAPER), date='2026-11-30',
    method='Read frozen result files; no robot, simulator, or new physics runs.',
    sources=sources), indent=2))
print(f'Frozen {len(sources)} sources in {DATA}')
