"""Message times (stamp, receive) of every stage around one recorded moment, for the runtime figure.
`run.sh timeline <run> <seconds after first deadman press> <length s>` -> $WORK/pooled_timeline.npz"""
import os
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.dont_write_bytecode = True
sys.path.insert(0, str(REPO / 'experiments/hardware/analysis'))
import catalog      # noqa: E402
import hwdata       # noqa: E402

TOPICS = {'/nuc/fabric/observations': 'overhead', '/oarbot_blue/azure_kinect/fabric/observations': 'wrist1',
          '/oarbot_silver/azure_kinect/fabric/observations': 'wrist2', '/nuc/fabric/gloves': 'gloves',
          '/fabric/hand_states': 'hands', '/fabric/estimated_state': 'estimate', '/fabric/twin/state': 'twin',
          '/fabric/twin/corners': 'corners', '/fabric/twin/follower_cmd/blue': 'command', '/fabric/twin/cbf_debug': 'filter'}
run, sec, length = catalog.BY_NAME[sys.argv[1]], float(sys.argv[2]), float(sys.argv[3])
t0 = hwdata.deadman_intervals(run)[0][0] + sec
acc = {v: [] for v in TOPICS.values()}
for topic, m, ts in hwdata.bag_reader(run, tuple(TOPICS)):
    if not t0 - 1.2 <= ts <= t0 + length + 1.2:
        continue
    h = getattr(m, 'header', None)
    s = hwdata.stamp(h) if h is not None else np.nan
    if TOPICS[topic] == 'estimate' and hasattr(m, 'measurement_stamp'):
        s = m.measurement_stamp.sec + m.measurement_stamp.nanosec * 1e-9
    acc[TOPICS[topic]].append((s - t0, ts - t0))
out = {k: np.array(v, float).reshape(-1, 2) for k, v in acc.items()}
est = np.load(hwdata.data_file(run, 'estimate.npz'))
use = ~est['predicted']
out['estimate'] = np.c_[est['measurement_ns'][use] / 1e9 - t0, est['received_ns'][use] / 1e9 - t0]
out['estimate'] = out['estimate'][(out['estimate'][:, 1] > -1.2) & (out['estimate'][:, 1] < length + 1.2)]
c = hwdata.cbf(run)
w = (c['t'] + .15 - t0 > -1) & (c['t'] + .15 - t0 < length + 1)
out['filter_ms'] = np.c_[c['t'][w] + .15 - t0, c['controller_ms'][w]]
np.savez(Path(os.environ.get('WORK', '/media/taha/ExtermeLinux/claude-1000/-home-taha-ros2-colcon-ws-src-oarbots/figures_work')) / 'timeline.npz', **out, length=length, run=run.id)
print({k: (v.shape, np.round(np.diff(v[:, 1])[:3], 3).tolist() if v.ndim == 2 and len(v) > 3 else '') for k, v in out.items()})
