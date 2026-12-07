"""Full-state simulation studies for paper_claude/v6 (30 Nov), on the unchanged capsule_cbf code. `experiments/figures/run.sh mc-v6`.

They answer what the two reviews in paper_claude/evaluation.md ask of the simulation. Plant, controller, limits and motions are
those of mc_fullstate.py (same seed and draws); nothing in capsule_cbf is changed.

  ablation  What do the force rows, the strain rows and their priority each add? The 75 motions of mc_fullstate (approach,
            overpull, both) and 25 new 'conflict' motions. New variants beside nominal / no_force_strain / filter / dist_qp_00:
              force_only         clearance + grasp force (the constraint set of Aksoy's thesis), with priority of force
              strain_only        clearance + strain rows, with priority of strain
              equal_priority     all rows of the filter in one group
              clearance_first    the filter's rows with clearance ranked above force and strain
            'conflict': the hands descend U(0.42, 0.56) m, deeper than the filter's documented range of 0.34 m, so that the
            desired clearance cannot be kept without loading the sheet; the other ranges are those of 'approach'.
  soft      What do the strain rows add? The 75 motions on the x0.1 stretch sheet of the material study (extension limit 10 %,
            force limit 20 N): force_only and strain_only beside the study's filter (mc_material/x0.1).
  weight    Does a grasp-distance limit see the sheet's weight? Sheets of 0.14, 0.42, 0.85 and 1.69 kg (areal density 0.2, 0.6,
            1.2, 2.4 kg/m2), x1 stiffness. The grasps start 2 cm inside the corners in x and y (4 cm of slack per edge), so
            every reserve below 4 cm starts inside its limit. Force limit 20 N on every sheet. Variants: no_force_strain, filter,
            dist_qp_00 / 10 / 20 / 35.
  lag       Does the desired clearance cover the arms' lag? approach motions, filter_hw = the hardware stack (cbf.json: clearance
            rows, 7-cell predictor, 0.15 m/s, 0.4 m/s2, 15 Hz; then the separation safeguard, reserve 3.5 cm, 2 /s, as a second
            projection). The robot velocity follows the command as measured on the arms (a11_arm: 50 ms dead time, 100 ms first-order
            lag), ideally, or after a pure delay of 0.5 s (the hand-to-robot following lag, a pessimistic case); the filter knows none
            of it. Desired clearance 2 cm and 9.5 cm (2 cm + 0.15 m/s x 0.5 s, the hardware value). Grasps start 2 cm inside the corners (4 cm of slack).
            (Revised after the pilot: without the safeguard the clearance rows alone overload this stiff sheet.)

Pilot first (SEED_OFFSET 1000: other motions than the study), then the study with the published seed. Every motion is run to the
end (motion, then 1 s of hold) so all variants see the same hands.
"""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import argparse
import dataclasses
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mc_fullstate as mc                                                   # noqa: E402
import warp as wp                                                           # noqa: E402
import capsule_cbf.sensitivity_cbf as module                                # noqa: E402
from capsule_cbf.benchmark import FRAME_DT, make_controller, nominal_command  # noqa: E402
from capsule_cbf.cloth_model import ClothMechanics                          # noqa: E402
from capsule_cbf.cloth_state import ClothState                              # noqa: E402
from capsule_cbf.scenario import build_plant                                # noqa: E402
from capsule_cbf.settings import load_settings                              # noqa: E402
from capsule_cbf.strain import TriangleStrain                               # noqa: E402

SOLVE = module.safety_qp
FAMILIES = ('approach', 'overpull', 'both', 'conflict')
SEED_OFFSET = int(os.environ.get('SEED_OFFSET', '0'))
HW = Path(__file__).resolve().parents[3] / 'src/fabric_twin/config/cbf.json'


def draw(family, index):
    if family != 'conflict':
        return mc.draw(family, index + SEED_OFFSET)
    rng = np.random.default_rng([mc.SEED, 3, index + SEED_OFFSET])
    descent, down, sx, sy = rng.uniform(.42, .56), rng.uniform(.08, .10), rng.uniform(-.02, .02), rng.uniform(-.02, .02)
    hands = rng.uniform(.92, 1., 2)
    leaders = np.array([[sx, sy, -down * h] for h in hands])
    return leaders, np.zeros((2, 3)), int(round(descent / down / FRAME_DT))


def settings(variant, margin=None, scale=1.):
    if variant.startswith('filter_hw'):
        cfg = load_settings(HW)
        return dataclasses.replace(cfg, top_cap_radius_scale=1., max_speed=.15, margin=cfg.margin if margin is None else margin,
                                   horizon_frames=20 // 4, horizon_stride=1, model_substeps=2)
    cfg = dataclasses.replace(load_settings(mc.FABRIC / 'capsule_cbf/config.json'), top_cap_radius_scale=1.,
                              weft_strain_limit=mc.EXTENSION_LIMIT[scale], warp_strain_limit=mc.EXTENSION_LIMIT[scale])
    if variant in ('no_force_strain', 'strain_only') or variant.startswith('dist_'):
        cfg = dataclasses.replace(cfg, tension_limit=0.)
    if variant in ('no_force_strain', 'force_only') or variant.startswith('dist_'):
        cfg = dataclasses.replace(cfg, strain_enabled=False)
    return cfg


def patch_solver(variant, home):
    """Group ranking of the rows (1 = first), or the grasp-distance rows; restores the library's solver otherwise."""
    module.safety_qp = SOLVE
    if hasattr(module, '_solve_without_distance'):
        del module._solve_without_distance
    if variant.startswith('dist_qp_'):
        return mc.DistanceRows(home, int(variant.split('_')[2]) / 1000)
    if variant in ('equal_priority', 'clearance_first'):
        def solve(center, rows, rhs, groups, lower, upper, **kw):
            g = np.asarray(groups, int)
            return SOLVE(center, rows, rhs, np.ones_like(g) if variant == 'equal_priority' else 1 - g, lower, upper, **kw)
        module.safety_qp = solve
    return None


def run(study, family, index, variant, density=.2, delay=0., margin=None, scale=1., tau=0., device='cuda:0'):
    leaders0, task, motion = draw(family, index)
    cfg = settings(variant, margin, scale)
    inset = .02 if study in ('weight', 'lag') else 0.
    plant = build_plant(device, 56, density, .85, iterations=mc.PLANT_ITERATIONS[0], linear_iterations=mc.PLANT_ITERATIONS[1],
                        substeps=mc.PLANT_ITERATIONS[2], inset=inset, top_cap_mode=cfg.top_cap_mode,
                        top_radius_scale=cfg.top_cap_radius_scale, tri_ke=(3.e4 * scale, 3.e4 * scale, 6.e3 * scale))
    home = plant.starts.copy()
    rest = plant.rest[plant.corners]
    strain = TriangleStrain(plant.model.tri_indices.numpy(), plant.model.tri_poses.numpy(), .02, .02, .2)
    zero = np.zeros((2, 3))
    for _ in range(mc.SETTLE):
        plant.step(zero, zero)
    period = 4 if variant.startswith('filter_hw') else 1
    distance = patch_solver(variant, rest)
    if variant == 'nominal':
        ctrl = None
    elif period == 1:
        ctrl = make_controller('sensitivity', plant, cfg, home)
    else:
        from capsule_cbf.reduced_cloth import ReducedCloth
        from capsule_cbf.sensitivity_cbf import SensitivityCbfController
        dt = period * FRAME_DT                              # as fabric_twin.cbf.TwinCbf builds it for a 15 Hz update
        red = ReducedCloth(plant.model, plant.patch, plant.corner_ids, plant.offsets, dt, cells=cfg.prediction_grid_cells,
                           substeps=cfg.model_substeps, stride=cfg.horizon_stride, jacobian=cfg.model_jacobian)
        ctrl = SensitivityCbfController(plant.capsule, red, home, .008, cfg, dt)
    guard = None
    if variant.startswith('filter_hw'):
        sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'src/fabric_twin'))
        from fabric_twin.stretch import StretchGuard, StretchSpec
        guard = StretchGuard(.84, .84, StretchSpec(edge_slack_m=.035, diagonal_slack_m=.035, alpha_per_s=2., max_speed_mps=.15))
    fine = ClothMechanics.from_newton(plant.model)
    patches = [plant.patch[plant.corner_ids == c] for c in range(4)]
    frames = max(mc.FRAMES, motion + 60)
    queue, steps, velocity = [], int(round(delay / FRAME_DT)), zero
    out = {k: [] for k in ('min_distance', 'force', 'extension', 'shear', 'command', 'nominal', 'corners', 'control_ms', 'status',
                           'slack_soft', 'slack_hard')}
    command, debug = zero, {'status': 'nominal'}
    for frame in range(frames):
        leaders = leaders0 if frame < motion else zero
        q, v = plant.state()
        corners = q[plant.corners]
        nominal = nominal_command(home, cfg, leaders, corners) + task
        begin = time.perf_counter()
        if ctrl is None:
            command = nominal
        elif frame % period == 0:
            if distance is not None:
                distance.measure(corners, leaders)
            command, debug = ctrl.update(ClothState(q, v), corners, leaders, period * FRAME_DT, nominal=nominal)
            if guard is not None:
                command, _ = guard.filter(corners[:2], corners[2:], leaders, command)
                ctrl.u_prev = command.copy()                # as fabric_twin's node reports the applied command back
                ctrl.history[ctrl.frame - 1] = np.r_[command.ravel(), leaders.ravel()]
        control_ms = 1e3 * (time.perf_counter() - begin)
        queue.append(np.array(command, float))
        target = queue[-1 - steps] if len(queue) > steps else zero
        velocity = target if tau <= 0 else velocity + (1 - np.exp(-FRAME_DT / tau)) * (target - velocity)
        plant.step(velocity, leaders)
        wp.synchronize_device(device)
        qn = plant.state()[0]
        m = strain.measures(qn)
        out['min_distance'].append(plant.capsule.distances(qn, .008)[0].min())
        out['force'].append([np.linalg.norm(fine.resultant(qn, p)) for p in patches])
        out['extension'].append(m[:, :2].max())
        out['shear'].append(abs(m[:, 2]).max())
        out['command'].append(np.array(command, float))
        out['nominal'].append(nominal)
        out['corners'].append(corners)
        out['control_ms'].append(control_ms)
        out['status'].append(debug.get('status'))
        for k in ('slack_soft', 'slack_hard'):
            out[k].append(debug.get(k, np.nan))
    module.safety_qp = SOLVE
    res = {k: np.array(x) for k, x in out.items()}
    res.update(leaders=leaders0, task=task, motion=motion, rest_corners=rest, density=density, delay=delay, tau=tau,
               margin=cfg.margin, scale=scale, seed_offset=SEED_OFFSET)
    return res


def jobs(study, n):
    """(file stem, kwargs) for every run, interleaved over motions so an interrupted batch stays balanced."""
    for i in range(n):
        if study == 'ablation':
            for f in FAMILIES:
                new = ('force_only', 'strain_only', 'equal_priority', 'clearance_first')
                for v in (new if f != 'conflict' else ('nominal', 'no_force_strain', 'filter', 'dist_qp_00') + new):
                    yield i, f'{f}_{i:03d}_{v}', dict(family=f, variant=v)
        elif study == 'reserve':                # grasp distance with reserves on the conflict motions, for a fair comparison (added
            for v in ('dist_qp_10', 'dist_qp_35'):      # 30 Nov after the first conflict motions, before their results were tabulated in full)
                yield i, f'conflict_{i:03d}_{v}', dict(family='conflict', variant=v)
        elif study == 'soft':
            for f in FAMILIES[:3]:
                for v in ('force_only', 'strain_only'):
                    yield i, f'{f}_{i:03d}_{v}', dict(family=f, variant=v, scale=.1)
        elif study == 'weight':
            for rho in (.2, .6, 1.2, 2.4):
                for f in FAMILIES[:3]:
                    for v in ('no_force_strain', 'filter', 'dist_qp_00', 'dist_qp_10', 'dist_qp_20', 'dist_qp_35'):
                        yield i, f'{f}_{i:03d}_{v}_m{rho:g}', dict(family=f, variant=v, density=rho)
        elif study == 'lag':
            for name, delay, tau in (('ideal', 0., 0.), ('measured', .05, .1), ('delay0.5', .5, 0.)):
                for margin in (.02, .095):
                    yield i, f'approach_{i:03d}_filter_hw_{name}_c{margin:g}', dict(family='approach', variant='filter_hw', delay=delay,
                                                                                    tau=tau, margin=margin)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('study', choices=('ablation', 'reserve', 'soft', 'weight', 'lag'))
    p.add_argument('--n', type=int, required=True, help='motions per family')
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--only', default='', help='comma-separated substrings a run name must contain (any of them)')
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    (a.output / 'design.json').write_text(json.dumps(dict(seed=mc.SEED, offset=SEED_OFFSET, study=a.study, n=a.n, doc=__doc__,
                                                          iterations=mc.PLANT_ITERATIONS), indent=1))
    wp.init()
    k, n = (int(x) for x in os.environ.get('SHARD', '0/1').split('/'))
    with wp.ScopedDevice('cuda:0'):
        for i, stem, kw in jobs(a.study, a.n):
            path = a.output / f'{stem}.npz'
            if i % n != k or path.exists() or (a.only and not any(x in stem for x in a.only.split(','))):
                continue
            t = time.time()
            res = run(a.study, kw.pop('family'), i, kw.pop('variant'), **kw)
            np.savez_compressed(path.with_suffix('.tmp.npz'), **res)
            path.with_suffix('.tmp.npz').rename(path)
            print(f'{stem:40s} clearance {100 * res["min_distance"].min():6.2f} cm  force {res["force"].max():7.2f} N  extension '
                  f'{100 * res["extension"].max():5.2f} %  shear {res["shear"].max():.2f}  relaxed '
                  f'{np.mean(np.char.startswith(res["status"].astype(str), "relaxed")):.2f}  {time.time() - t:.1f} s', flush=True)


if __name__ == '__main__':
    main()
