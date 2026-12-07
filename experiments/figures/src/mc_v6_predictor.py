"""Accuracy of the reduced predictor and of its analytic sensitivities on the full-state plant (paper_claude/v6, 30 Nov).
`experiments/figures/run.sh mc-v6-predictor N` -> $WORK/mc_v6/predictor (GPU).

The filter runs closed loop as in mc_fullstate / mc_v6 (x1 sheet). Every 15th frame the plant is saved and rolled out 20 frames
(0.33 s) from the same state with the command the filter chose and the current hand velocities held, which is what its predictor
assumes; the predicted barriers (clearance of the candidate particles, grasp force, KS strain) are compared with the plant's at
every output time. Every third sample, each of the six robot velocity components is perturbed by +-1 cm/s and the analytic
sensitivities are compared with the central differences of the plant. The allowance eta of each row at that time is stored too.
Motions: the study's seed, first N of each family (approach, overpull, both, conflict).
"""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import argparse
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mc_v6 as m6                                                          # noqa: E402
import mc_fullstate as mc                                                   # noqa: E402
import warp as wp                                                           # noqa: E402
from capsule_cbf.benchmark import FRAME_DT, make_controller, nominal_command  # noqa: E402
from capsule_cbf.cloth_state import ClothState                              # noqa: E402
from capsule_cbf.scenario import build_plant                                # noqa: E402

FD, EVERY, FD_EVERY = .01, 15, 45
CODE = dict(clearance=0, tension=1, strain=2)


def run(family, index):
    leaders0, task, motion = m6.draw(family, index)
    cfg = m6.settings('filter')
    plant = build_plant('cuda:0', 56, .2, .85, iterations=10, linear_iterations=16, substeps=8, inset=0., top_cap_mode=cfg.top_cap_mode,
                        top_radius_scale=cfg.top_cap_radius_scale)
    home, zero = plant.starts.copy(), np.zeros((2, 3))
    for _ in range(mc.SETTLE):
        plant.step(zero, zero)
    m6.patch_solver('filter', home)
    c = make_controller('sensitivity', plant, cfg, home)
    preds, sens, ms = [], [], []
    get = dict(clearance=lambda o, key: o[0][key], tension=lambda o, key: cfg.tension_limit - o[1][key], strain=lambda o, key: 1 - o[2][key])

    def outputs():
        d, _, T, K = c._measure(plant.state()[0])
        return d - cfg.margin, T, K
    for frame in range(motion + 20):
        leaders = leaders0 if frame < motion else zero
        q, v = plant.state()
        corners = q[plant.corners]
        begin = time.perf_counter()
        command, dbg = c.update(ClothState(q, v), corners, leaders, FRAME_DT, nominal=nominal_command(home, cfg, leaders, corners) + task)
        ms.append(1e3 * (time.perf_counter() - begin))
        if frame % EVERY == EVERY - 1:
            made = c.frame - 1
            pend = [(k, kind, key, p, g) for arr in c.pending for (kind, key, k, mk, p, g, _) in c.pending[arr] if mk == made]
            saved, u, now = plant.save(), np.array(command, float), outputs()

            def rollout(robots):
                plant.restore(saved)
                out = []
                for f in range(1, 21):
                    plant.step(robots, leaders)
                    if f % c.stride == 0:
                        out.append(outputs())
                return out
            real = rollout(u)
            for k, kind, key, p, g in pend:
                preds.append((frame, CODE[kind], key, k, p, get[kind](real[k], key), get[kind](now, key), dbg['conformal'][kind][k]))
            if frame % FD_EVERY == FD_EVERY - 1:
                grad = {}
                for a in range(6):
                    du = np.zeros(6)
                    du[a] = FD
                    plus, minus = rollout(u + du.reshape(2, 3)), rollout(u - du.reshape(2, 3))
                    for k, kind, key, p, g in pend:
                        if k in (4, 9):
                            grad.setdefault((kind, key, k), (g[:6], np.zeros(6)))[1][a] = (get[kind](plus[k], key) - get[kind](minus[k], key)) / (2 * FD)
                for (kind, key, k), (g, f) in grad.items():
                    sens.append((frame, CODE[kind], key, k, *g, *f))
            plant.restore(saved)
        plant.step(command, leaders)
        wp.synchronize_device('cuda:0')
    return dict(preds=np.array(preds, float).reshape(-1, 8), sens=np.array(sens, float).reshape(-1, 16), ms=np.array(ms), stride_s=c.stride * FRAME_DT,
                coarse_particles=len(c.red.source))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--n', type=int, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    wp.init()
    with wp.ScopedDevice('cuda:0'):
        for i in range(a.n):
            for family in m6.FAMILIES:
                path = a.output / f'{family}_{i:03d}.npz'
                if path.exists():
                    continue
                t = time.time()
                res = run(family, i)
                np.savez_compressed(path.with_suffix('.tmp.npz'), **res)
                path.with_suffix('.tmp.npz').rename(path)
                e = res['preds']
                print(f"{path.stem}: {len(e)} predictions, {len(res['sens'])} gradients, {time.time() - t:.0f} s", flush=True)


if __name__ == '__main__':
    main()
