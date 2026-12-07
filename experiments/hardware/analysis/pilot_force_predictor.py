#!/usr/bin/env python3
"""Pilot for a force prediction that works on the identified twin (paper_claude/v7, 30 Nov). `fabric_run.sh paper pilot_force run` is not
wired: run through the same environment as shadow_filters. GPU, read only.

States: 45 per carry, evenly spaced over the commanded window, from the recorded twin states of five PILOT carries
(E3 box_1 live_164441, live_171907; E3 box_2 live_181815; E4 over-pull live_185038, live_190001). The other 18 carries are not touched here:
whatever is selected from this pilot is confirmed on them. Each state is rolled out in the fine twin for 0.33 s under held grasp velocities
(robots: the recorded command; hands: the recorded velocity) and under +-2 cm/s on each robot component.

Predictors of the grasp force: coarse14 (the paper's), full (the same linear implicit model on all 841 particles, cells=0), finejac (reduced
motion of coarse14, lifted to the fine mesh, with the fine mesh's force Jacobian), and, for reference, persistence.
Predictors of clearance, on one FIXED set of particles (the 40 closest to the obstacle now, closer than 25 cm), so no selection by the
prediction itself: full reduced motion (as run), input-driven; for coarse7, coarse14, full.
"""
import json
import os
import sys
import time
from dataclasses import replace

os.environ.setdefault('WARP_CACHE_PATH', '/tmp/oarbots-fabric-audit-gpu')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import catalog
import hwdata
for p in ('src/fabric_twin', 'scripts/hw'):
    sys.path.insert(0, str(catalog.REPO / p))
from fabric_twin.cbf import TwinCbf, default_settings_path, load_settings
from fabric_twin.cloth import TwinCloth
from fabric_twin.node import load_twin_config
from prediction_eval import obstacle_for

PILOT = ('live_164441', 'live_171907', 'live_181815', 'live_185038', 'live_190001')
FD = .02


def carry(name):
    run = catalog.BY_NAME[name]
    spec = obstacle_for(run.folder, load_twin_config(run.folder / 'cell/twin.yaml')[0])
    tw, opt = hwdata.twin(run), hwdata.twin_cfg(run)['cbf']
    t, c = tw['times_ns'] / 1e9, hwdata.cbf(run)
    ct, cq = hwdata.corners(run)
    iv = hwdata.deadman_intervals(run)
    cl = TwinCloth(spec, cq[np.searchsorted(ct, iv[0][0])])
    hw = load_settings(default_settings_path())
    make = lambda s: TwinCbf(cl, s, int(opt['period']), float(opt['max_speed_mps']), float(opt['margin_m'])).controller   # noqa: E731
    load = replace(hw, tension_limit=10., strain_enabled=True, weft_strain_limit=.1, warp_strain_limit=.1)
    C = dict(coarse7=make(replace(hw, observer_gain=0.)), coarse14=make(replace(load, prediction_grid_cells=14, observer_gain=0.)),
             full=make(replace(load, prediction_grid_cells=0, observer_gain=0.)))
    out = []
    a, b = iv[0]
    for tt in np.linspace(a + 2, b - 2, 45):
        i = int(np.argmin(np.abs(t - tt)))
        k = int(np.argmin(np.abs(c['t'] + hwdata.delay_sec(run) - tt)))
        g = cq[int(np.argmin(np.abs(ct - t[i])))]
        cl.targets = cl.to_twin(g)
        cl.set_external(np.zeros((cl.count, 3)))
        u = cl.vector_to_twin(np.nan_to_num(c['final'][k]))
        lead = cl.vector_to_twin(np.nan_to_num(c['leader'][k]))
        V = np.vstack((u, lead))
        q_w, v_w = tw['positions'][i].astype(float), tw['velocities'][i].astype(float)

        def roll(vel):
            cl.targets = cl.to_twin(g)
            cl.set_state(q_w, v_w)
            res = []
            for f in range(1, 21):
                cl.step(cl.to_world(cl.to_twin(g) + vel * f / 60.))
                if f % 4 == 0:
                    res.append(cl.state_twin()[0])
            return res
        real = roll(V)
        cl.targets = cl.to_twin(g)
        cl.set_state(q_w, v_w)
        q, vv = cl.state_twin()
        ref = C['coarse14']
        fine, patches, cap = ref.red.fine, ref.fine_patches, ref.capsule
        T = lambda x: np.array([np.linalg.norm(fine.resultant(x, p)) for p in patches])                           # noqa: E731
        d0 = cap.distances(q, ref.particle_radius)[0]
        near = np.argsort(d0)[:40]
        near = near[d0[near] < .25]
        T0, Treal = T(q), np.array([T(x) for x in real])
        dreal = np.array([cap.distances(x, ref.particle_radius)[0][near] for x in real])
        row = dict(T0=T0.tolist(), Treal=Treal.tolist(), near=int(len(near)), pred={}, ms={}, clear={}, grad={})
        for nm, ctl in C.items():
            red, hz = ctl.red, ctl.red.horizon
            s = time.perf_counter()
            qc, vc = red.restrict(q), red.restrict(vv)
            hz.linearize(qc)
            o = hz.predict(qc, vc, q[cl.corner_particles], V, ctl.outputs, None)
            if nm != 'coarse7':
                f0 = [red.fine.resultant(q, p) for p in ctl.fine_patches]
                jac = [red.coarse.resultant_jacobian(qc, p).reshape(3, -1) for p in ctl.coarse_patches]
                dT = [np.stack([jac[c_] @ o['sq'][n].reshape(-1, 12) for n in range(ctl.outputs)]) for c_ in range(4)]
                row['pred'][nm] = [[float(np.linalg.norm(f0[c_] + dT[c_][n] @ V.ravel())) for c_ in range(4)] for n in range(ctl.outputs)]
                row['grad'][nm] = [[(f0[c_] / max(np.linalg.norm(f0[c_]), 1e-9) @ dT[c_][n])[:6].tolist() for c_ in range(4)] for n in range(ctl.outputs)]
            row['ms'][nm] = 1e3 * (time.perf_counter() - s)
            # clearance of the fixed set: reduced motion (as run) and input-driven
            if len(near):
                w = red.lift[near]
                mot = np.stack([w @ (o['q'][n] - qc) for n in range(ctl.outputs)])
                inp = np.stack([(w @ o['sq'][n].reshape(len(qc), -1)).reshape(len(near), 3, 12) @ V.ravel() for n in range(ctl.outputs)])
                row['clear'][nm] = dict(
                    full=[(100 * np.abs(cap.distances(q[near] + mot[n], ref.particle_radius)[0] - dreal[n])).tolist() for n in (0, 2, 4)],
                    inp=[(100 * np.abs(cap.distances(q[near] + inp[n], ref.particle_radius)[0] - dreal[n])).tolist() for n in (0, 2, 4)],
                    persist=[(100 * np.abs(d0[near] - dreal[n])).tolist() for n in (0, 2, 4)])
        # finejac: coarse14 motion, lifted to the fine mesh, fine force Jacobian
        red = ref.red
        qc, vc = red.restrict(q), red.restrict(vv)
        red.horizon.linearize(qc)
        o = red.horizon.predict(qc, vc, q[cl.corner_particles], V, ref.outputs, None)
        W = red.lift.tocsr()
        fj = []
        for c_ in range(4):
            J = fine.resultant_jacobian(q, patches[c_]).reshape(3, -1)
            fj.append([J @ np.asarray(W @ o['sq'][n].reshape(len(qc), -1)).reshape(len(q), 3, 12).reshape(-1, 12) for n in range(ref.outputs)])
        f0 = [fine.resultant(q, p) for p in patches]
        row['pred']['finejac'] = [[float(np.linalg.norm(f0[c_] + fj[c_][n] @ V.ravel())) for c_ in range(4)] for n in range(ref.outputs)]
        row['grad']['finejac'] = [[(f0[c_] / max(np.linalg.norm(f0[c_]), 1e-9) @ fj[c_][n])[:6].tolist() for c_ in range(4)] for n in range(ref.outputs)]
        # finite differences of the fine twin
        fd = np.zeros((5, 4, 6))
        for a_ in range(6):
            du = np.zeros(6)
            du[a_] = FD
            plus, minus = roll(V + np.vstack((du.reshape(2, 3), np.zeros((2, 3))))), roll(V - np.vstack((du.reshape(2, 3), np.zeros((2, 3)))))
            for n in range(5):
                fd[n, :, a_] = (T(plus[n]) - T(minus[n])) / (2 * FD)
        row['fd'] = fd.tolist()
        out.append(row)
    return out


if __name__ == '__main__':
    res = {}
    for n in PILOT:
        t0 = time.time()
        res[n] = carry(n)
        print(n, len(res[n]), f'{time.time() - t0:.0f} s', flush=True)
        json.dump(res, open(catalog.WORK / 'pilot_force.json', 'w'))
