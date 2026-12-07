"""Randomised full-state cases of the force / strain / clearance study (paper Section V-B), on the unchanged benchmark.

The paper's study has three hand-picked scenarios (obstacle approach, over-pull, approach + over-pull). This draws N random
cases of each family and runs every case with the nominal command, the predictive CBF safety filter, and the filter
without its force and strain rows (the paper's ablation). Plant, controller and limits are capsule_cbf's own
(fabric_sim_isaacsim_newton 3b943b1, config.json); nothing is tuned here. Sampling ranges were fixed before running and
stay inside the filter's documented operating range (hand speed <= 0.10 m/s, descent <= 0.34 m):

  hands down   by U(0.26, 0.34) m at U(0.08, 0.10) m/s, each hand scaled by U(0.92, 1.0)   (approach families)
  hands sideways  U(-0.02, 0.02) m/s in x, U(-0.02, 0.02) m/s in y                           (approach families)
  unsafe pull  U(0.02, 0.06) m/s on the robot grasps, each scaled by U(0.85, 1.0), direction within +-25 deg of -y
                                                                                             (pull families)

(A one-case-per-family smoke test used descents of 0.17-0.33 m, which mostly did not reach the obstacle; the range above
replaced it before the batch and the smoke results were discarded.)

Run through `experiments/figures/run.sh mc [N]`. Finished cases are skipped, so it can be resumed.
"""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

FABRIC = Path('/home/taha/ros2_colcon_ws/src/fabric_sim_isaacsim_newton')
sys.dont_write_bytecode = True
sys.path.insert(0, str(FABRIC))
import warp as wp                                                           # noqa: E402
from capsule_cbf.benchmark import FRAME_DT, make_controller, nominal_command  # noqa: E402
from capsule_cbf.cloth_model import ClothMechanics                           # noqa: E402
from capsule_cbf.cloth_state import ClothState                               # noqa: E402
from capsule_cbf.scenario import build_plant                                 # noqa: E402
from capsule_cbf.settings import load_settings                               # noqa: E402
from capsule_cbf.strain import TriangleStrain                                # noqa: E402

FAMILIES = ('approach', 'overpull', 'both')
FRAMES, SETTLE, SEED = 300, 90, 20261128        # motion lasts descent / speed (2.6-4.25 s), then hold


def draw(family, index):
    rng = np.random.default_rng([SEED, FAMILIES.index(family), index])
    descent, down, sx, sy = rng.uniform(.26, .34), rng.uniform(.08, .10), rng.uniform(-.02, .02), rng.uniform(-.02, .02)
    hands = rng.uniform(.92, 1., 2)
    pull, angle, robots = rng.uniform(.02, .06), np.deg2rad(rng.uniform(-25, 25)), rng.uniform(.85, 1., 2)
    leaders = np.array([[sx, sy, -down * h] for h in hands]) if family != 'overpull' else np.zeros((2, 3))
    task = (np.array([[pull * r * np.sin(angle), -pull * r * np.cos(angle), 0.] for r in robots])
            if family != 'approach' else np.zeros((2, 3)))
    return leaders, task, int(round(descent / down / FRAME_DT))


# Grasp-distance baseline (29 Nov, for paper_claude/v5), fixed before it was run. Clearance rows of the filter, no force or
# strain rows, plus the grasp-distance CBF of v5 eq. (11), n_ij'(v_j - v_i) <= alpha_s (l_ij - s - d_ij), for the five pairs
# that include a robot, with priority over clearance as on hardware. alpha_s = 2 1/s (hardware value). Two forms:
#   dist_qp_XX    the rows join the filter's QP as its priority group (the stronger form: one joint solution)
#   dist_post_XX  the hardware code itself (fabric_twin StretchGuard) as a second projection of the filter's command
# XX = reserve s in mm: 00, 10, 20, 35 (qp) and 00, 35 (post). 35 is the hardware reserve, which covers sensing error that
# this full-state study does not have; the sheet here starts at its rest span, so s > 0 starts outside the limit. The
# reserve 00 is the fair main comparison; all are reported. Same seed and cases as the first batch.
DIST_ALPHA, DIST_PAIRS, DIST_SCALE = 2., ((0, 2), (1, 3), (0, 1), (0, 3), (1, 2)), .001   # row unit 1 mm/s
DIST_VARIANTS = ('dist_qp_00', 'dist_qp_10', 'dist_qp_20', 'dist_qp_35', 'dist_post_00', 'dist_post_35')


# Material study (29 Nov, for paper_claude/v5), fixed before it was run. The user's claim: force and strain limits are physical
# and carry over to sheets of other material, a grasp-distance limit does not know the material. The same 75 motions on four
# sheets: warp, weft and shear stretch stiffness x3, x1, x0.3, x0.1 (bending, mass and geometry unchanged). Before any
# controller was run, the sheets were only settled: pulling a robot corner 1 cm past the rest span loads a grasp with
# 137 / 46 / 14 / 5 N, so the materials differ as intended. Limits: grasp force 20 N on every sheet (what a grasp tolerates);
# extension 2 % on x3 and x1, 5 % on x0.3, 10 % on x0.1 (a more elastic sheet may stretch more; chosen here, not measured);
# shear cosine 0.2. Grasp distance: reserves 0 and 1 cm, the values that did best on x1, unchanged on every sheet. The
# proposed filter knows the material (paper: identified from a warm-up); filter_model1 is the same filter believing the
# sheet is x1, which shows what the knowledge of the material is worth. Main variants: no_force_strain, dist_qp_00, dist_qp_10,
# filter, filter_model1. The run on x1 reuses the earlier results (filter_model1 = filter there).
EXTENSION_LIMIT = {3.: .02, 1.: .02, .3: .05, .1: .10}
MATERIAL = float(os.environ.get('MATERIAL', '1'))
# PD iterations, PCG iterations and substeps of the simulated sheet; the study uses 10, 16, 8. Other values only for the
# convergence check of the stiff sheet (run.sh mc-converge).
PLANT_ITERATIONS = tuple(int(x) for x in os.environ.get('PLANT_ITERATIONS', '10,16,8').split(','))


class DistanceRows:
    """Appends the grasp-distance rows to the controller's QP; capsule_cbf itself is not changed."""

    def __init__(self, home, reserve):
        import capsule_cbf.sensitivity_cbf as module
        self.limit = {(i, j): np.linalg.norm(home[j] - home[i]) - reserve for i, j in DIST_PAIRS}
        self.rows, self.rhs = np.empty((0, 6)), np.empty(0)
        solve = module.safety_qp if not hasattr(module, '_solve_without_distance') else module._solve_without_distance
        module._solve_without_distance = solve

        def with_distance(center, rows, rhs, groups, lower, upper, **kw):
            return solve(center, np.vstack((np.asarray(rows).reshape(-1, 6), self.rows)), np.r_[rhs, self.rhs],
                         np.r_[np.asarray(groups, int), np.ones(len(self.rhs), int)], lower, upper, **kw)
        module.safety_qp = with_distance

    def measure(self, corners, leaders):
        rows, rhs = [], []
        for (i, j), limit in self.limit.items():
            delta = corners[j] - corners[i]
            d = np.linalg.norm(delta)
            n = delta / d
            row, known = np.zeros(6), 0.
            for c, sign in ((i, -1.), (j, 1.)):
                if c < 2:
                    row[3 * c:3 * c + 3] -= sign * n
                else:
                    known += sign * n @ leaders[c - 2]
            rows.append(row / DIST_SCALE)
            rhs.append((known - DIST_ALPHA * (limit - d)) / DIST_SCALE)
        self.rows, self.rhs = np.array(rows), np.array(rhs)


def settings(variant):
    import dataclasses
    # The paper's study (report Section 10) used the clearance reference surface of radius scale 1.0; config.json has 2.0
    # since 4 Nov. Pinned to the study's value; `check` below reproduces its published scenario minima.
    cfg = dataclasses.replace(load_settings(FABRIC / 'capsule_cbf/config.json'), top_cap_radius_scale=1.,
                              weft_strain_limit=EXTENSION_LIMIT[MATERIAL], warp_strain_limit=EXTENSION_LIMIT[MATERIAL])
    if variant == 'no_force_strain' or variant.startswith('dist_'):
        cfg = dataclasses.replace(cfg, tension_limit=0., strain_enabled=False)
    return cfg


def run(family, index, variant, device='cuda:0'):
    if index < 0:                       # the published scenarios (benchmark.SCENARIOS), to check the setup
        from capsule_cbf.benchmark import SCENARIOS
        leaders0, task, motion, _ = SCENARIOS[{'approach': 'descend', 'overpull': 'pull', 'both': 'descend_pull'}[family]]
    else:
        leaders0, task, motion = draw(family, index)
    import capsule_cbf.sensitivity_cbf as module
    if hasattr(module, '_solve_without_distance'):
        module.safety_qp = module._solve_without_distance
    cfg = settings(variant)
    stiffness = {} if MATERIAL == 1. else dict(tri_ke=(3.e4 * MATERIAL, 3.e4 * MATERIAL, 6.e3 * MATERIAL))
    plant = build_plant(device, 56, .2, .85, iterations=PLANT_ITERATIONS[0], linear_iterations=PLANT_ITERATIONS[1],
                        substeps=PLANT_ITERATIONS[2], inset=0.,
                        top_cap_mode=cfg.top_cap_mode, top_radius_scale=cfg.top_cap_radius_scale, **stiffness)
    home = plant.starts.copy()
    strain = TriangleStrain(plant.model.tri_indices.numpy(), plant.model.tri_poses.numpy(), .02, .02, .2)
    zero = np.zeros((2, 3))
    for _ in range(SETTLE):
        plant.step(zero, zero)
    if variant == 'filter_model1':                  # the filter's model is a x1 sheet whatever the plant is
        from types import SimpleNamespace
        believed = build_plant(device, 56, .2, .85, iterations=10, linear_iterations=16, inset=0.,
                               top_cap_mode=cfg.top_cap_mode, top_radius_scale=cfg.top_cap_radius_scale)
        ctrl = make_controller('sensitivity', SimpleNamespace(**{**vars(plant), 'model': believed.model}), cfg, home)
    else:
        ctrl = make_controller('nominal' if variant == 'nominal' else 'sensitivity', plant, cfg, home)
    distance = guard = None
    if variant.startswith('dist_'):
        _, form, mm = variant.split('_')
        if form == 'qp':
            distance = DistanceRows(home, int(mm) / 1000)
        else:
            sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'src/fabric_twin'))
            from fabric_twin.stretch import StretchGuard, StretchSpec
            guard = StretchGuard(.84, .84, StretchSpec(edge_slack_m=int(mm) / 1000, diagonal_slack_m=int(mm) / 1000,
                                                       alpha_per_s=DIST_ALPHA, max_speed_mps=cfg.max_speed))
    fine = ClothMechanics.from_newton(plant.model)
    patches = [plant.patch[plant.corner_ids == c] for c in range(4)]
    out = {k: [] for k in ('min_distance', 'force', 'extension', 'shear', 'command', 'nominal', 'corners', 'control_ms',
                           'measure_ms', 'linearize_ms', 'predict_ms', 'rows_ms', 'qp_ms', 'status', 'slack_soft',
                           'slack_hard', 'q')}
    for frame in range(FRAMES):
        leaders = leaders0 if frame < motion else zero
        q, v = plant.state()
        corners = q[plant.corners]
        nominal = nominal_command(home, cfg, leaders, corners) + task
        begin = time.perf_counter()
        if distance is not None:
            distance.measure(corners, leaders)
        command, debug = (nominal, {'status': 'nominal'}) if ctrl is None else ctrl.update(
            ClothState(q, v), corners, leaders, FRAME_DT, nominal=nominal)
        if guard is not None:
            command, _ = guard.filter(corners[:2], corners[2:], leaders, command)
            ctrl.u_prev = command.copy()                        # as fabric_twin's node reports the applied command back
            ctrl.history[ctrl.frame - 1] = np.r_[command.ravel(), leaders.ravel()]
        control_ms = 1e3 * (time.perf_counter() - begin)
        plant.step(command, leaders)
        wp.synchronize_device(device)
        qn = plant.state()[0]
        m = strain.measures(qn)
        out['min_distance'].append(plant.capsule.distances(qn, .008)[0].min())
        out['force'].append([np.linalg.norm(fine.resultant(qn, p)) for p in patches])
        out['extension'].append(m[:, :2].max())
        out['shear'].append(abs(m[:, 2]).max())
        out['command'].append(np.asarray(command))
        out['nominal'].append(nominal)
        out['corners'].append(corners)
        out['control_ms'].append(control_ms)
        out['status'].append(debug.get('status'))
        for k in ('measure_ms', 'linearize_ms', 'predict_ms', 'rows_ms', 'qp_ms', 'slack_soft', 'slack_hard'):
            out[k].append(debug.get(k, np.nan))
        if frame % 10 == 9:
            out['q'].append(qn.astype(np.float32))
    res = {k: np.array(v) for k, v in out.items()}
    res['q'] = res['q'].astype(np.float32)
    res.update(leaders=leaders0, task=task, motion=motion, tris=plant.model.tri_indices.numpy())
    return res


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--n', type=int, default=40, help='cases per family')
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--variants', default='nominal,filter,no_force_strain')
    p.add_argument('--material', default=None, help='stretch stiffness scale of the sheet; sets MATERIAL')
    p.add_argument('--families', default=','.join(FAMILIES))
    a = p.parse_args()
    global MATERIAL
    if a.material:
        MATERIAL = float(a.material)
        assert MATERIAL in EXTENSION_LIMIT
    a.output.mkdir(parents=True, exist_ok=True)
    (a.output / 'design.json').write_text(json.dumps(dict(
        seed=SEED, families=FAMILIES, frames=FRAMES, settle=SETTLE, doc=__doc__), indent=1))
    wp.init()
    k, n = (int(x) for x in os.environ.get('SHARD', '0/1').split('/'))
    with wp.ScopedDevice('cuda:0'):
        for i in ([-1] if a.n < 0 else range(k, a.n, n)):                       # interleaved, so an interrupted batch stays balanced
            for family in a.families.split(','):
                for variant in a.variants.split(','):
                    path = a.output / f"{family}_{'check' if i < 0 else f'{i:03d}'}_{variant}.npz"
                    if path.exists():
                        continue
                    t = time.time()
                    res = run(family, i, variant)
                    np.savez_compressed(path.with_suffix('.tmp.npz'), **res)
                    path.with_suffix('.tmp.npz').rename(path)
                    print(f'{path.stem:28s} clearance {100 * res["min_distance"].min():6.2f} cm  force '
                          f'{res["force"].max():7.2f} N  extension {100 * res["extension"].max():5.2f} %  '
                          f'{time.time() - t:.1f} s', flush=True)


if __name__ == '__main__':
    main()
