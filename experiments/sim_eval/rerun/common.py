"""Shared paths, settings and provenance for the simulation re-runs (docs/fabric-analysis-procedure.md §9). Started
2026-11-25. R1 replays the 15-16 Nov datasets with the hardware-era twin (HW_*); the Isaac re-runs (R2, R3, R6) use the
clean bench the user asked for on 2026-11-25 (CLEAN_*, below), not a copy of the hardware.

The 15-16 Nov study (tag sim-eval-2026-11-16) stays as it is: its datasets are read, never written. New data go to
$SIM_EVAL_DATA/rerun_2026-11/<r#>/, results to experiments/sim_eval/results_rerun/<r#>/ with provenance.json.
"""
import copy
import hashlib
import json
import os
import subprocess
import sys
from datetime import datetime
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
ANALYSIS = REPO / 'experiments/sim_eval/analysis'
SIM = Path(os.environ.get('OARBOT_SIM', '/media/taha/ExtermeLinux/oarbot_simulation'))
DATA = Path(os.environ.get('SIM_EVAL_DATA', SIM / 'logs/sim_eval'))
RERUN = DATA / 'rerun_2026-11'
RESULTS = REPO / 'experiments/sim_eval/results_rerun'
PY = os.environ.get('SIM_EVAL_PYTHON', str(Path.home() / 'venvs/fabric_ros/bin/python'))
HW_TWIN = REPO / 'experiments/hardware/cell/twin.yaml'          # the cell as restored after the experiments (§2)
SIM_TWIN = REPO / 'src/fabric_sim_cell/config/twin_limits_2026-11-19.yaml'

# Sim cameras in twin.depth.npz (fabric_twin.recorder DEPTH_TOPICS): 0 Blue wrist, 1 Silver wrist, 2 overhead (NUC).
# The hardware fits and the live twin used Blue's wrist and the overhead only.
HW_CAMERAS = '0,2'

# Procedure §9.1: what changes from the 15-16 Nov study to the hardware era. Sheet values are the stand-in sheet's
# (strip-measured bending, weighed density); stretch is fitted in simulation (R2) at the twin's numerics.
HW_SHEET = dict(areal_density_kg_m2=0.215, bend=[1.4e-5, 1.4e-5, 1.4e-5], grip_insets_m=[0.0, 0.0, 0.0, 0.0],
                self_collision=False, cells_x=28, cells_y=28, substeps=8, iterations=6, linear_iterations=3)
HW_LIMITS = dict(margin_m=0.095, max_speed_mps=0.15, delay_sec=0.15, edge_slack_m=0.035, diagonal_slack_m=0.035)


# ---------------------------------------------------------------------------------------------------- clean bench
# 2026-11-25 (user): the simulation is a fair, isolated test of the loop and its safety layers, not a copy of the
# hardware. No setup errors (exact hand input from the plant, exact calibration, no drift), hand motion within the
# robots' speed limit, the default simple box, no limitations that cause violations (no arm lag or delivery loss, no
# workspace walls). Carbon sheet. Violations only where they are made on purpose: no-solution pulls and conflicts
# between the stretch guard and obstacle avoidance. The updated warm-up (person cues) and the stretch + bending
# identification are added. Plant grips: the plant's 3 cm patch; the twin holds the same 3 cm patch (R1: a point-grip
# twin replays the 3 cm clamp at ~13 mm against ~3 mm, and its grip fit trades that model error for 4-12 cm offsets).
CARBON = dict(stretch=(3.e4, 3.e4, 6.e3), bend=(.002, .001, .0005))        # the plant's and twin's nominal Style3D
MATERIALS = {'A': dict(stretch=1., bend=1.), 'S': dict(stretch=.5, bend=3.)}  # hidden plant scales (twin: nominal)
STRUCTURES = {  # plant meshes (sim_eval run_id.sh): matched = the twin's class (exact truth), fine = the rehearsal plant
    'matched': ['--grid-x', '28', '--grid-y', '28', '--cell-x', '0.03', '--cell-y', '0.03', '--gripper-size', '2',
                '--iterations', '6', '--linear-iterations', '3'],
    'fine': []}
CLEAN_SHEET = dict(self_collision=False, cells_x=28, cells_y=28, substeps=8, iterations=6, linear_iterations=3,
                   patch_m=0.03)
CLEAN_LIMITS = dict(margin_m=0.095, max_speed_mps=0.15, delay_sec=0.15, edge_slack_m=0.035, diagonal_slack_m=0.035)
HAND_SPEED_LIMIT = 0.15     # the robots' speed cap: no hand motion faster than this


def material_args(name):
    m = MATERIALS[name]
    s, b = CARBON['stretch'], CARBON['bend']
    return ['--tri-ke-weft', f"{s[0] * m['stretch']:.6g}", '--tri-ke-warp', f"{s[1] * m['stretch']:.6g}",
            '--edge-ke-weft', f"{b[0] * m['bend']:.6g}", '--edge-ke-warp', f"{b[1] * m['bend']:.6g}",
            '--edge-ke-shear', f"{b[2] * m['bend']:.6g}"]


def clean_twin(out, *, stretch_scale=1., bend_scale=1., margin=None, cbf=True, guard=True, feedback=True,
               identification=False, warmup_at=60.0, extra=None, comment=''):
    """The twin of the clean bench: the simulated cell's twin (carbon nominal, the box it shares with the plant) with
    self-contact off, the 3 cm patch grips, the current limits (margin 9.5 cm, 0.15 m/s, slack 3.5 cm, delay 0.15 s)
    and the updated warm-up; stretch (weft, warp) and bending scaled by the identified values. identification: the CBF
    passes the nominal unfiltered and the warm-up starts at `warmup_at` s (datasets); otherwise no warm-up."""
    c = yaml.safe_load(SIM_TWIN.read_text())
    sh = c['sheet']
    sh.update(copy.deepcopy(CLEAN_SHEET))
    sh.pop('grip_insets_m', None)
    sh['stretch'] = [CARBON['stretch'][0] * stretch_scale, CARBON['stretch'][1] * stretch_scale, CARBON['stretch'][2]]
    sh['bend'] = [v * bend_scale for v in CARBON['bend']]
    c['cbf'].update(margin_m=CLEAN_LIMITS['margin_m'] if margin is None else float(margin),
                    max_speed_mps=CLEAN_LIMITS['max_speed_mps'], controller='none' if identification or not cbf else 'sensitivity')
    c['runtime'].update(delay_sec=CLEAN_LIMITS['delay_sec'], warmup_at_sec=float(warmup_at) if identification else -1.0)
    c['stretch_guard'].update(enabled=bool(guard), edge_slack_m=CLEAN_LIMITS['edge_slack_m'],
                              diagonal_slack_m=CLEAN_LIMITS['diagonal_slack_m'], max_speed_mps=CLEAN_LIMITS['max_speed_mps'])
    c.setdefault('feedback', {})['enabled'] = bool(feedback)
    c['warmup'] = yaml.safe_load(HW_TWIN.read_text())['warmup']
    for section, values in (extra or {}).items():
        c.setdefault(section, {}).update(values)
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    Path(out).write_text(f'# clean simulation bench twin ({datetime.now():%Y-%m-%d %H:%M}); {comment}\n'
                         + yaml.safe_dump(c, sort_keys=False))
    return c


def identified_material(structure='fine', material='S'):
    """(stretch_scale, bend_scale) the warm-up identified for this plant (R2: median over repeats of the fit with the
    grips held at their exact measurements, each hypothesis started from the live twin's state; bending only where
    identified). None until R2's table exists."""
    s = RESULTS / 'r2' / 'summary.json'
    if not s.exists():
        return None
    r = json.loads(s.read_text()).get(f'{structure}_{material}_twinstart')
    if not r:
        return None
    # stretch: the fitted value only where the 1 mm interval is bounded on both sides in every repeat; a still hold that
    # bounds it only from below leaves the nominal (if it lies inside the interval) or the interval's lower end
    if all(all(b) for b in r['stretch_bounded']):
        stretch = float(r['stretch_scale'][0])
    else:
        lo = max(iv[0] for iv in r['stretch_within_1mm'])
        stretch = 1. if lo <= 1. else lo
    return stretch, float(r['bend_scale_used'][0])


def hw_twin_config(base, out, *, sheet=None, limits=True, extra=None, comment=''):
    """A twin YAML for the simulated cell with the hardware-era settings.

    base: the simulated cell's twin YAML (runtime frames and topics of the sim) or a dataset's recorded twin.yaml.
    sheet: overrides of the sheet section (default HW_SHEET); limits: the hardware CBF margin, speed, delay and slack.
    extra: {section: {key: value}} applied last. The warm-up section is copied from the hardware cell (procedure §9.1).
    """
    c = yaml.safe_load(Path(base).read_text())
    c['sheet'].update(copy.deepcopy(HW_SHEET if sheet is None else sheet))
    if limits:
        c['cbf']['margin_m'] = HW_LIMITS['margin_m']
        c['cbf']['max_speed_mps'] = HW_LIMITS['max_speed_mps']
        c['runtime']['delay_sec'] = HW_LIMITS['delay_sec']
        c['stretch_guard'].update(edge_slack_m=HW_LIMITS['edge_slack_m'], diagonal_slack_m=HW_LIMITS['diagonal_slack_m'],
                                  max_speed_mps=HW_LIMITS['max_speed_mps'])
        hw = yaml.safe_load(HW_TWIN.read_text())
        c['warmup'] = hw['warmup']
    for section, values in (extra or {}).items():
        c.setdefault(section, {}).update(values)
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    Path(out).write_text(f'# simulation re-run twin ({datetime.now():%Y-%m-%d %H:%M}) from {base}\n# {comment}\n'
                         + yaml.safe_dump(c, sort_keys=False))
    return c


def _git(repo, *args):
    try:
        return subprocess.run(['git', '-C', str(repo), *args], capture_output=True, text=True).stdout.strip()
    except OSError:
        return None


def digest(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        while chunk := f.read(1 << 24):
            h.update(chunk)
    return h.hexdigest()


def write_provenance(out_dir, *, step, params=None, inputs=(), datasets=()):
    """provenance.json (procedure §11): both commits, dirty files, settings, small-input checksums, datasets used."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    dirty = _git(REPO, 'status', '--porcelain', '--', 'experiments/sim_eval', 'scripts/hw', 'src')
    record = dict(step=step, date=datetime.now().astimezone().isoformat(timespec='seconds'),
                  oarbots_commit=_git(REPO, 'rev-parse', 'HEAD'), oarbots_dirty=dirty.splitlines() if dirty else [],
                  oarbot_simulation_commit=_git(SIM, 'rev-parse', 'HEAD'),
                  oarbot_simulation_dirty=(_git(SIM, 'status', '--porcelain') or '').splitlines(),
                  command=' '.join(sys.argv), params=params or {},
                  datasets=[str(d) for d in datasets],
                  inputs={str(p): digest(p) for p in inputs if Path(p).exists()},
                  clean_sheet=CLEAN_SHEET, clean_limits=CLEAN_LIMITS, carbon=CARBON, materials=MATERIALS,
                  hand_speed_limit=HAND_SPEED_LIMIT)
    (out_dir / 'provenance.json').write_text(json.dumps(record, indent=1))
    return record


def check_drive():
    if not os.path.ismount('/media/taha/ExtermeLinux'):
        raise SystemExit('/media/taha/ExtermeLinux is not mounted: the simulation and its data are on it')


# ---------------------------------------------------------------------------------------------------- Isaac runs
SIM_CELL_CONFIG = REPO / 'src/fabric_sim_cell/config'
TELEOP = REPO / 'src/fabric_sim_cell/scripts/run_teleop_replay.sh'


IDEAL_FRAMES = ['oarbot_blue/ideal_grip', 'oarbot_silver/ideal_grip']     # the plant's --ideal-grips TF frames


def estimator_config(out, two_cameras=False, ideal_grips=False):
    """The simulated cell's fast estimator, optionally without Silver's wrist camera among its inputs (the hardware
    estimator used Blue's wrist and the overhead) and with the robot grips measured at the plant's ideal grips."""
    c = yaml.safe_load((SIM_CELL_CONFIG / 'estimator_fast.yaml').read_text())
    for section in c.values():
        if not isinstance(section, dict):
            continue
        if two_cameras and 'observation_topics' in section:
            section['observation_topics'] = [t for t in section['observation_topics'] if 'oarbot_silver' not in t]
        if ideal_grips and 'robot_grip_frames' in section:
            section['robot_grip_frames'] = list(IDEAL_FRAMES)
    Path(out).write_text(f'# estimator_fast.yaml (two cameras: {two_cameras}, ideal grips: {ideal_grips})\n'
                         + yaml.safe_dump(c, sort_keys=False))
    return out


def isaac_run(out, *, hand_script, duration, twin_yaml, plant=(), launch=(), manifest=None, record_depth=False,
              obstacle_yaml=None, two_cameras=False, arm_log=True, twin_start=12.0, hands='oracle', sheet_args=(),
              ideal_grips=False):
    """One plant run through run_teleop_replay.sh (hand script -> leader corners; gloves; the twin commands both
    robot grips through --external-followers). Writes OUT/manifest.json; a failed run moves to <parent>/failed/.
    Returns the exit status (0 also when the run already exists)."""
    import shutil
    import time
    check_drive()
    out = Path(out)
    if (out / 'manifest.json').exists():
        print(f'{out.name} exists; skipping', flush=True)
        return 0
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    shutil.copy(twin_yaml, out / 'twin.yaml')
    if ideal_grips:    # the twin measures the robot grips where the plant holds the cloth (--ideal-grips)
        c = yaml.safe_load((out / 'twin.yaml').read_text())
        c['runtime']['robot_grip_frames'] = list(IDEAL_FRAMES)
        (out / 'twin.yaml').write_text('# with the plant\'s ideal grips\n' + yaml.safe_dump(c, sort_keys=False))
    launch = ['twin:=true', 'twin_commands:=true', f'twin_config:={out / "twin.yaml"}', f'twin_record:={out / "twin.npz"}',
              *(['twin_record_depth:=true'] if record_depth else []), *launch]
    if two_cameras or ideal_grips:
        launch.append(f'estimator_config:={estimator_config(out / "estimator.yaml", two_cameras, ideal_grips)}')
    if obstacle_yaml:
        shutil.copy(obstacle_yaml, out / 'obstacle.yaml')
        launch.append(f'twin_obstacle_file:={out / "obstacle.yaml"}')
    plant = ['--external-followers', '--overhead-hz', '15', '--follower-max-speed', str(CLEAN_LIMITS['max_speed_mps']),
             *map(str, sheet_args), *(['--arm-log', str(out / 'arm.npz')] if arm_log else []),
             *(['--ideal-grips'] if ideal_grips else []), *map(str, plant)]
    started = datetime.now().astimezone().isoformat(timespec='seconds')
    t0 = time.time()
    env = dict(os.environ, DURATION=str(int(duration)), TWIN_START=str(twin_start))
    with open(out / 'run.log', 'w') as f:
        status = subprocess.call([str(TELEOP), str(hand_script), str(out), hands, ' '.join(launch), ' '.join(plant)],
                                 stdout=f, stderr=subprocess.STDOUT, env=env)
    record = dict(manifest or {}, hands=hands, ideal_grips=bool(ideal_grips), exit_status=status, started=started, wall_sec=round(time.time() - t0),
                  hand_script=str(hand_script), duration_s=duration, plant_args=' '.join(plant), launch_args=' '.join(launch),
                  oarbots_commit=_git(REPO, 'rev-parse', 'HEAD'),
                  oarbots_dirty=(_git(REPO, 'status', '--porcelain', '--', 'src', 'experiments/sim_eval') or '').splitlines(),
                  oarbot_simulation_commit=_git(SIM, 'rev-parse', 'HEAD'),
                  oarbot_simulation_dirty=(_git(SIM, 'status', '--porcelain') or '').splitlines())
    (out / 'manifest.json').write_text(json.dumps(record, indent=1))
    print(f'{out.name} exit {status} ({record["wall_sec"]} s)', flush=True)
    if status != 0:
        failed = out.parent / 'failed'
        failed.mkdir(exist_ok=True)
        shutil.move(str(out), str(failed / f'{out.name}_{datetime.now():%H%M%S}'))
    return status


# ---------------------------------------------------------------------------------------------------- hand scripts
PLANT_START = [[-.42, -.42, 1.05], [.42, -.42, 1.05], [-.42, .42, 1.05], [.42, .42, 1.05]]


def carry_script(out, speed, descent=0.55, shift=0.08, rise=0.30, start=13.0, gather=0.02, rate=60.):
    """The S4 carry (hands lower `descent` past the obstacle, shift +/-`shift` sideways, rise `rise`), every leg at the
    peak hand speed `speed` (m/s; cosine legs, peak = pi/2 x mean). Writes OUT (times_ns, corners as the plant's truth
    file, leaders only). Returns (duration_s, motion_window_s)."""
    import numpy as np
    if speed > HAND_SPEED_LIMIT + 1e-9:
        raise ValueError(f'hand speed {speed} m/s exceeds the robots\' limit {HAND_SPEED_LIMIT} m/s (clean bench)')
    legs = [((0, 0, -descent), 2.), ((shift, 0, 0), 1.), ((-2 * shift, 0, 0), 1.), ((shift, 0, 0), 2.), ((0, 0, rise), 3.)]
    t, segments = start, []
    for d, hold in legs:
        d = np.array(d, float)
        duration = np.linalg.norm(d) / speed * np.pi / 2
        segments.append((d, t, duration))
        t += duration + hold
    total = float(np.ceil(t + 1.))
    tt = np.arange(1, int(round(total * rate)) + 1) / rate
    corners = np.repeat(np.array(PLANT_START)[None], len(tt), axis=0)
    g = .5 * (1 - np.cos(np.pi * np.clip((tt - 10.5) / 2., 0., 1.))) * gather
    corners[:, 2, 0] += g
    corners[:, 3, 0] -= g
    for d, t0, duration in segments:
        corners[:, 2:] += (.5 * (1 - np.cos(np.pi * np.clip((tt - t0) / duration, 0., 1.))))[:, None, None] * d
    np.savez(out, times_ns=(tt * 1e9).round().astype(np.int64), corners=corners)
    return total, [start, min(total, t + 1.)]
