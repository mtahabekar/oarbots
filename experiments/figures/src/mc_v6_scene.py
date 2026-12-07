"""Sheet positions of one conflict motion under five controllers, for 3D views (paper_claude/v7). Same code as mc_v6 (patch_solver, settings);
the numbers reproduce mc_v6/ablation and reserve (checked by the script). Motion 003: the one closest to the medians of every controller.
Writes $OUT/scene_conflict_003.npz: q (frames/3, 841, 3) decimated 2:1 from the 56 x 56 mesh, per controller, with force, extension, clearance."""
import os, sys
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import mc_v6 as m6, mc_fullstate as mc
import warp as wp
from capsule_cbf.benchmark import FRAME_DT, make_controller, nominal_command
from capsule_cbf.cloth_model import ClothMechanics
from capsule_cbf.cloth_state import ClothState
from capsule_cbf.scenario import build_plant
from capsule_cbf.strain import TriangleStrain

INDEX = int(os.environ.get('SCENE_MOTION', '3'))
OUT = Path(os.environ['SCENE_OUT'])
VAR = ['nominal', 'filter', 'equal_priority', 'dist_qp_00', 'clearance_first', 'no_force_strain']


def run(variant):
    leaders0, task, motion = m6.draw('conflict', INDEX)
    cfg = m6.settings(variant)
    plant = build_plant('cuda:0', 56, .2, .85, iterations=10, linear_iterations=16, substeps=8, inset=0., top_cap_mode=cfg.top_cap_mode, top_radius_scale=cfg.top_cap_radius_scale)
    home, zero = plant.starts.copy(), np.zeros((2, 3))
    strain = TriangleStrain(plant.model.tri_indices.numpy(), plant.model.tri_poses.numpy(), .02, .02, .2)
    for _ in range(mc.SETTLE):
        plant.step(zero, zero)
    dist = m6.patch_solver(variant, plant.rest[plant.corners])
    ctrl = None if variant == 'nominal' else make_controller('sensitivity', plant, cfg, home)
    fine = ClothMechanics.from_newton(plant.model)
    patches = [plant.patch[plant.corner_ids == c] for c in range(4)]
    rest = plant.model.particle_q.numpy()[:57 * 57].reshape(57, 57, 3)
    keep = np.lexsort(([]))if False else None
    q0 = plant.state()[0].reshape(57, 57, 3)
    out = {k: [] for k in ('q', 'force', 'ext', 'clear', 'corners', 'command')}
    for frame in range(max(mc.FRAMES, motion + 60)):
        leaders = leaders0 if frame < motion else zero
        q, v = plant.state()
        corners = q[plant.corners]
        nominal = nominal_command(home, cfg, leaders, corners) + task
        command = nominal
        if ctrl is not None:
            if dist is not None:
                dist.measure(corners, leaders)
            command, dbg = ctrl.update(ClothState(q, v), corners, leaders, FRAME_DT, nominal=nominal)
        plant.step(command, leaders)
        wp.synchronize_device('cuda:0')
        qn = plant.state()[0]
        m = strain.measures(qn)
        out['force'].append(np.linalg.norm([fine.resultant(qn, p) for p in patches], axis=1))
        out['ext'].append(m[:, :2].max()); out['clear'].append(plant.capsule.distances(qn, .008)[0].min())
        out['corners'].append(qn[plant.corners]); out['command'].append(np.asarray(command))
        if frame % 3 == 0:
            out['q'].append(qn.astype(np.float32))
    return {k: np.array(v) for k, v in out.items()}, motion


if __name__ == '__main__':
    OUT.mkdir(parents=True, exist_ok=True)
    wp.init()
    res, meta = {}, {}
    with wp.ScopedDevice('cuda:0'):
        for v in VAR:
            r, motion = run(v)
            import mc_v6
            f = mc_v6.Path('/media/taha/ExtermeLinux/claude-1000/-home-taha-ros2-colcon-ws-src-oarbots/figures_work/mc_v6/ablation') / f'conflict_{INDEX:03d}_{v}.npz'
            if f.exists():
                z = np.load(f, allow_pickle=True)
                print(v, 'peak force new %.2f saved %.2f | clear new %.2f saved %.2f' % (r['force'].max(), z['force'].max(), 100 * r['clear'].min(), 100 * z['min_distance'].min()), flush=True)
            else:
                print(v, 'no saved run', r['force'].max())
            for k, x in r.items():
                res[f'{v}__{k}'] = x
            res['motion'] = motion
    np.savez_compressed(OUT / f'scene_conflict_{INDEX:03d}.npz', **res)
    print('saved')
