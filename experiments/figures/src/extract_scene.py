"""One recorded moment of a run as a self-contained scene (robot link poses from TF, depth points, observer, twin, grasps,
filter record, obstacle) for the 3D renders: `run.sh scene <run> <seconds after first deadman press> <name>`."""
import json
import os
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.dont_write_bytecode = True
sys.path.insert(0, str(REPO / 'experiments/hardware/analysis'))
import catalog                       # noqa: E402
import hwdata                        # noqa: E402


def mat(t):
    q = t.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = t.translation.x, t.translation.y, t.translation.z
    return m


def tf_at(run, t):
    best, parent, dist = {}, {}, {}
    for topic, m, ts in hwdata.bag_reader(run, ('/tf', '/tf_static')):
        for x in m.transforms:
            s, c = hwdata.stamp(x.header), x.child_frame_id
            d = 0. if topic == '/tf_static' else abs(s - t)
            if c not in best or d < dist[c]:
                best[c], parent[c], dist[c] = mat(x.transform), x.header.frame_id, d
    out = {}
    for c in best:
        m, f, n = np.eye(4), c, 0
        while f in best and n < 60:
            m, f, n = best[f] @ m, parent[f], n + 1
        if f == 'world':
            out[c] = m
    return out


def main():
    name, sec, tag = sys.argv[1], float(sys.argv[2]), sys.argv[3]
    run = catalog.BY_NAME[name]
    t = hwdata.deadman_intervals(run)[0][0] + sec
    c, tw, dep = hwdata.cbf(run), hwdata.twin(run), hwdata.depth(run)
    est = np.load(hwdata.data_file(run, 'estimate.npz'))
    i = int(np.argmin(np.abs(c['t'] - t)))
    k = int(np.argmin(np.abs(tw['times_ns'] / 1e9 - t)))
    use = np.flatnonzero(~est['predicted'])
    e = use[int(np.argmin(np.abs(est['measurement_ns'][use] / 1e9 - t)))]
    out = dict(t=t, run=run.id, twin_q=tw['positions'][k], twin_v=tw['velocities'][k], uv=tw['uv'],
               est_q=est['positions'][e], est_v=est['velocities'][e], est_cov=est['covariance'][e],
               est_vis=est['visibility'][e], clear=c['clear'][i], nominal=c['nominal'][i], cbf_out=c['cbf_out'][i],
               final=c['final'][i], leader=c['leader'][i])
    ct, cq = hwdata.corners(run)
    out['grips'] = cq[int(np.argmin(np.abs(ct - t)))]
    for cam in np.unique(dep['camera']):
        sel = np.flatnonzero((dep['camera'] == cam) & (np.abs(dep['t'] - t) < .20))
        out[f'depth_{cam}'] = np.concatenate([dep['points'][dep['offsets'][j]:dep['offsets'][j + 1]] for j in sel]) \
            if len(sel) else np.zeros((0, 3))
    import a1_contact
    sil = a1_contact.silver_depth(run)
    if sil is not None and len(sil['t']):
        sel = np.flatnonzero(np.abs(sil['t'] - t) < .20)
        out['depth_silver'] = np.concatenate([sil['points'][sil['offsets'][j]:sil['offsets'][j + 1]] for j in sel]) \
            if len(sel) else np.zeros((0, 3))
    for fr, m in tf_at(run, t).items():
        out['tf:' + fr] = m
    out['obstacle'] = json.dumps(hwdata.obstacle(run))
    img, _ = hwdata.preview_image(run, t)
    if img is not None:
        out['photo'] = img
    d = Path(os.environ.get('WORK', '/media/taha/ExtermeLinux/claude-1000/-home-taha-ros2-colcon-ws-src-oarbots/figures_work')) / 'scenes'
    d.mkdir(exist_ok=True)
    np.savez_compressed(d / f'{tag}.npz', **out)
    print(tag, run.id, f'clear {100 * out["clear"]:.1f} cm', {k: np.shape(v) for k, v in out.items() if not k.startswith('tf:')})


if __name__ == '__main__':
    main()
