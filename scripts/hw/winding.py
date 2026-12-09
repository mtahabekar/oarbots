#!/usr/bin/env python3
"""Wrist cable winding: each arm's true (unwrapped) joint angles, tracked across runs (fabric_run.sh winding ...).

Why (8 Dec 2026): the Kinova driver publishes joints 1, 4, 5, 6 normalised to +-180 deg (kinova-ros2
kinova_arm.cpp: angles::normalize_angle). Near the wrist singularity (joint 5 ~ 0) joints 4 and 6 counter-rotate:
in live_155534 Blue's joint 4 turned +390 deg and joint 6 -402 deg while the gripper kept its orientation, a full
turn of cable twist that the wrapped angles do not show. The start-pose move then took the shortest wrapped path:
it left the twist in, and from more than 180 deg away it spun further the same way.

State: /home/taha/fabric_hw_data/winding.json, per robot the unwrapped joint angles (rad) and the reported angles
they belong to. The neutral (untwisted) winding is the one where the unwrapped angles equal the reported ones at
the start pose (grasp.yaml), set by `reset` after the operator has checked that the cables are not twisted.
  reset              both arms at the start pose with untwisted cables: unwrapped := reported (live)
  update <run>       add a run's motion from its bag (/oarbot_<robot>/joint_states at 50 Hz, unwrapped)
  neutral            after a start-pose move that unwound: unwrapped := reported (live)
  show               turns per joint now (live reported vs tracked), exit 1 if any arm is a turn or more off
  unwrapped <robot>  the six unwrapped angles now (rad), for grasp_joints.py --unwrapped
  max-turns <robot>  the largest |turns| from untwisted over joints 1/4/5/6 now ("unknown" without a state)
  replay <run>...    estimate the winding after a sequence of runs from neutral, each followed by a shortest-path
                     start pose (the behaviour before this fix); does not change the state
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

STATE = Path('/home/taha/fabric_hw_data/winding.json')
STORE = Path('/home/taha/fabric_hw_data')
ROBOTS = ('blue', 'silver')
CONTINUOUS = (0, 3, 4, 5)   # joints 1, 4, 5, 6 (grasp_joints.py)
TAU = 2*math.pi


def load():
    return json.loads(STATE.read_text()) if STATE.exists() else {}


def save(state):
    STATE.write_text(json.dumps(state, indent=1))


def live_joints(seconds=4.):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    rclpy.init()
    node, q = Node('winding'), {}
    for r in ROBOTS:
        node.create_subscription(JointState, f'/oarbot_{r}/joint_states', lambda m, r=r: q.__setitem__(r, list(m.position[:6])), 10)
    end = time.time()+seconds
    while time.time() < end and len(q) < 2:
        rclpy.spin_once(node, timeout_sec=.05)
    node.destroy_node()
    rclpy.shutdown()
    missing = [r for r in ROBOTS if r not in q]
    if missing:
        sys.exit(f'winding: no joint states from {missing}')
    return {r: np.array(v) for r, v in q.items()}


def carry(unwrapped, reported_now):
    """Unwrapped angles for a new reported reading, continuing a tracked state (nearest turn per joint)."""
    u = np.array(reported_now, float)
    for j in CONTINUOUS:
        u[j] += TAU*round((unwrapped[j]-reported_now[j])/TAU)
    return u


def turns(state, robot, reported):
    s = state[robot]
    u = carry(np.array(s['unwrapped']), np.array(reported))
    neutral = np.array(s['neutral'])
    return u, (u-neutral)/TAU


def bag_joints(run):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState
    bag = STORE/f'{run.parent.name}_{run.name}'/'bag'
    if not bag.exists():
        bag = run/'bag'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=''), rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[f'/oarbot_{r}/joint_states' for r in ROBOTS]))
    out = {r: [] for r in ROBOTS}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        out[topic.split('/')[1][len('oarbot_'):]].append(deserialize_message(raw, JointState).position[:6])
    return {r: np.array(v) for r, v in out.items() if len(v)}


def motion(q):
    """Unwrapped change from the first to the last sample; joints step < 3 deg per 20 ms sample."""
    return np.unwrap(q, axis=0)[-1]-np.unwrap(q, axis=0)[0], q[0], q[-1]


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else 'show'
    state = load()
    if cmd == 'reset':
        q = live_joints()
        for r in ROBOTS:
            state[r] = dict(unwrapped=q[r].tolist(), reported=q[r].tolist(), neutral=q[r].tolist(), time=time.time(),
                            source='reset (operator: cables untwisted)')
        save(state)
        print('winding reset: the current angles are the untwisted ones')
    elif cmd == 'neutral':
        q = live_joints()
        for r in ROBOTS:
            if r not in state:   # never assume untwisted: only `reset` (the operator's word) starts tracking
                print(f'{r}: not tracked (fabric_run.sh winding reset once the cables are seen untwisted)')
                continue
            if r in state:
                u, k = turns(state, r, q[r])
                if np.any(np.abs(k[list(CONTINUOUS)]) > .5):
                    print(f'{r}: still {np.round(k[list(CONTINUOUS)], 2).tolist()} turns off: not marked neutral')
                    continue
            state[r] = dict(unwrapped=q[r].tolist(), reported=q[r].tolist(),
                            neutral=state.get(r, {}).get('neutral', q[r].tolist()), time=time.time(), source='start pose')
        save(state)
    elif cmd == 'update':
        run = Path(sys.argv[2]).resolve()
        if not state:
            print('winding: no state (fabric_run.sh winding reset with untwisted cables): run not added'); return 1
        for r, q in bag_joints(run).items():
            d, first, last = motion(q)
            u0 = carry(np.array(state[r]['unwrapped']), first)
            state[r].update(unwrapped=(u0+d).tolist(), reported=last.tolist(), time=time.time(), source=run.name)
            k = (u0+d-np.array(state[r]['neutral']))/TAU
            print(f'winding after {run.name}: {r} joints 1/4/5/6 {np.round(k[list(CONTINUOUS)], 2).tolist()} turns')
        save(state)
    elif cmd == 'show':
        if not state:
            print('winding: no state. With both arms at the start pose and the cables untwisted: fabric_run.sh winding reset')
            return 1
        q, bad = live_joints(), False
        for r in ROBOTS:
            u, k = turns(state, r, q[r])
            kc = k[list(CONTINUOUS)]
            bad |= bool(np.any(np.abs(kc) >= .5))
            print(f'{r}: joints 1/4/5/6 {np.round(kc, 2).tolist()} turns from untwisted (last update: {state[r]["source"]})')
        return 1 if bad else 0
    elif cmd == 'unwrapped':
        r = sys.argv[2]
        if r not in state:
            return 1
        u, _ = turns(state, r, live_joints()[r])
        # grasp_joints.py takes the start pose (within +-180 deg) as untwisted: count turns from the untwisted angles
        n = np.array(state[r]['neutral'])
        u[list(CONTINUOUS)] -= TAU*np.round((n-np.angle(np.exp(1j*n)))/TAU)[list(CONTINUOUS)]
        print(' '.join(f'{v:.6f}' for v in u))
    elif cmd == 'max-turns':
        r = sys.argv[2]
        if r not in state:
            print('unknown'); return 1
        _, k = turns(state, r, live_joints()[r])
        print(f'{float(np.max(np.abs(k[list(CONTINUOUS)]))):.2f}')
    elif cmd == 'replay':
        import yaml
        target = {r: np.array(v, float) for r, v in yaml.safe_load(
            (Path(__file__).resolve().parents[2]/'experiments/hardware/cell/grasp.yaml').read_text()).items() if r in ROBOTS}
        k = {r: np.zeros(6) for r in ROBOTS}   # turns from neutral at the start of each run
        for arg in sys.argv[2:]:
            run = Path(arg).resolve()
            try:
                joints = bag_joints(run)
            except Exception as error:  # noqa: BLE001
                print(f'{run.name}: no bag ({error.__class__.__name__})'); continue
            parts = []
            for r, q in joints.items():
                d, first, last = motion(q)
                u_end = target[r]+TAU*k[r]+(np.unwrap(q, axis=0)[-1]-np.unwrap(q, axis=0)[0])+(first-target[r])
                # the shortest-path start pose afterwards: ends at the target, the nearest whole turn
                k[r] = np.round((u_end-target[r])/TAU)
                parts.append(f'{r} {k[r][list(CONTINUOUS)].astype(int).tolist()}')
            print(f'{run.name}: after its start pose, turns joints 1/4/5/6: ' + '; '.join(parts))
    else:
        print(__doc__); return 2
    return 0


if __name__ == '__main__':
    sys.exit(main())
