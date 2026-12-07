"""Re-run the reduced predictor on a recorded moment (scene npz from extract_scene): lifted fine predictions over the 0.33 s
horizon under the recorded nominal and filtered commands, and d(position)/d(robot velocity) per particle (Eq. 4)."""
import os
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.dont_write_bytecode = True
for p in ('experiments/hardware/analysis', 'src/fabric_twin', 'scripts/hw'):
    sys.path.insert(0, str(REPO / p))
import catalog                                                       # noqa: E402
from fabric_twin.cloth import TwinCloth                              # noqa: E402
from fabric_twin.cbf import TwinCbf                                  # noqa: E402
from fabric_twin.node import load_twin_config                        # noqa: E402
from prediction_eval import obstacle_for                             # noqa: E402
from capsule_cbf.settings import load_settings                       # noqa: E402

tag = sys.argv[1]
path = Path(os.environ.get('WORK', '/media/taha/ExtermeLinux/claude-1000/-home-taha-ros2-colcon-ws-src-oarbots/figures_work')) / 'scenes' / f'{tag}.npz'
d = dict(np.load(path, allow_pickle=True))
run = catalog.BY_ID[str(d['run'])]
spec = obstacle_for(run.folder, load_twin_config(run.folder / 'cell/twin.yaml')[0])
cloth = TwinCloth(spec, d['grips'])
cloth.targets = cloth.to_twin(d['grips'])
cloth.set_state(d['twin_q'].astype(float), d['twin_v'].astype(float))
cbf = TwinCbf(cloth, load_settings(REPO / 'src/fabric_twin/config/cbf.json'), period=4, max_speed=.15, margin=.095)
red = cbf.controller.red
q, v = cloth.state_twin()
qc, vc = red.restrict(q), red.restrict(v)
red.horizon.linearize(qc)
corners = q[cloth.corner_particles]
out = {}
for name, u in (('nominal', d['nominal']), ('filtered', d['cbf_out'])):
    vel = np.concatenate([cloth.vector_to_twin(u), cloth.vector_to_twin(d['leader'])])
    pr = red.horizon.predict(qc, vc, corners, vel, cbf.controller.outputs)
    lifted = np.stack([q + red.lift @ (pr['q'][k] - qc) for k in range(len(pr['q']))])
    out['pred_' + name] = np.stack([cloth.to_world(x) for x in lifted])
    out['pred_coarse_' + name] = np.stack([cloth.to_world(x) for x in pr['q']])
    print(name, 'clearance now', cbf.capsule.distances(q, spec.particle_radius)[0].min().round(4), '->',
          [cbf.capsule.distances(x, spec.particle_radius)[0].min().round(4) for x in lifted])
S = (red.lift @ pr['sq'][-1].reshape(len(qc), -1)).reshape(len(q), 3, 12)
out['sens'] = np.linalg.norm(S[..., :6].reshape(len(q), -1), axis=1)
out['coarse_shape'] = np.array(red.grid_shape)
out['coarse_source'] = red.source
out['dist'] = cbf.capsule.distances(q, spec.particle_radius)[0]
fp = [red.fine_patch[red.fine_corner_ids == c] for c in range(4)]
out['grasp_force'] = np.stack([cloth.vector_to_world(np.asarray(red.fine.resultant(q, p))[None])[0] for p in fp])
print('grasp force (N)', out['grasp_force'].round(3).tolist(), np.linalg.norm(out['grasp_force'], axis=1).round(3))
d.update(out)
np.savez_compressed(path, **d)
