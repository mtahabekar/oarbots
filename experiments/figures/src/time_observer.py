"""Compute time of every EnKF observer update on recorded input (GPU otherwise idle), several carries pooled; the same
measurement as paper_claude/v4/evidence/time_observer.py (one carry). `run.sh replays observer` -> $WORK/observer_ms.npz"""
import os
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.dont_write_bytecode = True
for p in ('experiments/hardware/analysis', 'scripts/hw', 'src/fabric_twin'):
    sys.path.insert(0, str(REPO / p))
import catalog                                                              # noqa: E402
import hwdata                                                               # noqa: E402
from identify_replay import data_file                                       # noqa: E402
from fabric_reference_reconstruction.bag import extract, read_bag           # noqa: E402
from fabric_state_estimator.config import load_config                       # noqa: E402
from fabric_state_estimator.ensemble import EnsembleObserver                # noqa: E402
from fabric_state_estimator.observations import ObservationBuilder          # noqa: E402
from fabric_state_estimator.physics import make_physics                     # noqa: E402

total, advance, runs = [], [], []
names = sys.argv[1:] or ['live_162658', 'live_164441', 'live_171907', 'live_175723', 'live_183403', 'live_190001', 'live_220422',
                         'live_230601', 'live_235519', 'live_005849']
for name in names:
    run = catalog.BY_NAME[name]
    iv = hwdata.deadman_intervals(run)[0]
    lo, hi = int((iv[0] + 10) * 1e9), int((iv[0] + 40) * 1e9)
    mesh, physics, spec, runtime, options, _ = load_config(run.folder / 'cell/estimator.yaml')

    def messages():
        for topic, m in read_bag(data_file(run.folder, 'bag'), 'mcap'):
            st = getattr(getattr(m, 'header', None), 'stamp', None)
            if topic in ('/tf', '/tf_static') or st is None or lo <= st.sec * 10 ** 9 + st.nanosec <= hi:
                yield topic, m
    frames, dropped = extract(messages(), mesh, runtime, max_frames=10 ** 7, stride=1)
    obs = EnsembleObserver(mesh, make_physics(mesh, physics), spec, ObservationBuilder(mesh, **options))
    ms, adv, orig = [], [], obs.physics.advance

    def timed(*a, **k):
        b = time.perf_counter()
        r = orig(*a, **k)
        adv.append(1e3 * (time.perf_counter() - b))
        return r
    obs.physics.advance = timed
    for f in frames:
        b = time.perf_counter()
        obs.assimilate(f)
        ms.append(1e3 * (time.perf_counter() - b))
    total.append(ms[5:])
    advance.append(adv[5:])
    runs.append(name)
    print(name, len(frames), np.percentile(ms[5:], [50, 95]).round(1), flush=True)
    np.savez(Path(os.environ['WORK']) / 'observer_ms.npz', total=np.concatenate(total), advance=np.concatenate(advance), runs=runs)
