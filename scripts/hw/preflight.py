"""Before every run: is everything the run needs streaming? (`fabric_run.sh preflight`; run by twin, go, warmup-twin)

Measures, from the laptop on the session domain, the streams a run uses or records and prints one line each.
Expected rates are the ones cell_up.sh step 6 measures (joint states 50 Hz, F/T raw 97 / calibrated 80 Hz,
camera info 15 Hz, deadman 50 Hz); perception's live output on 8 Dec 2026: gloves ~15 Hz, observations ~4 Hz.
A stream passes at 80 % of its rate (perception: 50 %, its rate follows the scene).

A stream that reads nothing is measured once more before it counts as down: the laptop can take a while to
discover restarted nodes, and a needless Silver restart opens its fingers. For every stream still down the
script prints `FIX <action>`; fabric_run.sh runs them:
  restart <robot>   the robot's session: arm, guard, wrist camera (Silver's also runs both F/T sensors)
  session nuc       the overhead camera's session
  session tablet    the deadman
  perception        perception on all three cameras
  bridges           the joint-mode CBF bridges
Exit 0 when nothing is down, 1 otherwise.
"""
import collections
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from fabric_state_msgs.msg import FabricObservations, GloveObservations
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR
from sensor_msgs.msg import CameraInfo, JointState
from std_msgs.msg import Bool

WINDOW_S = 6.
CAMERAS = {'overhead': '/nuc', 'blue': '/oarbot_blue/azure_kinect', 'silver': '/oarbot_silver/azure_kinect'}


def streams():
    """(name, topic, type, qos, expected Hz, pass fraction, fix)."""
    out = []
    for r in ('blue', 'silver'):
        out += [(f'{r} arm joint states', f'/oarbot_{r}/joint_states', JointState, 10, 50, .8, f'restart {r}'),
                # Both Rokubis are read by Silver's session (hosts/silver.args: hosted_ft:=blue).
                (f'{r} F/T raw', f'/oarbot_{r}/force_torque_raw', WrenchStamped, SENSOR, 97, .8, 'restart silver'),
                (f'{r} F/T calibrated', f'/oarbot_{r}/force_torque_calibrated', WrenchStamped, SENSOR, 80, .8,
                 'restart silver')]
    for cam, ns in CAMERAS.items():
        fix = 'session nuc' if cam == 'overhead' else f'restart {cam}'
        out.append((f'{cam} camera', f'{ns}/rgb/camera_info', CameraInfo, SENSOR, 15, .8, fix))
        out.append((f'{cam} perception gloves', f'{ns}/fabric/gloves', GloveObservations, SENSOR, 15, .5, 'perception'))
        out.append((f'{cam} perception observations', f'{ns}/fabric/observations', FabricObservations, SENSOR, 4, .5,
                    'perception'))
    out.append(('tablet deadman', '/tablet_gui/deadman', Bool, 10, 50, .8, 'session tablet'))
    return out


def measure(node, table, seconds):
    count = collections.Counter()
    diag = {}
    subs = [node.create_subscription(typ, topic, lambda m, name=name: count.update([name]), qos)
            for name, topic, typ, qos, *_ in table]
    for r in ('blue', 'silver'):
        def on_diag(m, r=r):
            for s in m.status:
                for part in ('command_guard', 'fabric_cbf_bridge'):
                    if s.name.endswith(part):
                        diag[(r, part)] = s.message
        subs.append(node.create_subscription(DiagnosticArray, f'/oarbot_{r}/diagnostics', on_diag, 10))
    end = time.time()+seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=.05)
    for s in subs:
        node.destroy_subscription(s)
    return {name: count[name]/seconds for name, *_ in table}, diag


def main():
    rclpy.init()
    node = Node('preflight')
    table = streams()
    rates, diag = measure(node, table, WINDOW_S)
    silent = [row for row in table if rates[row[0]] == 0]
    if silent or len(diag) < 4:   # look again before calling anything down
        again, diag2 = measure(node, table, WINDOW_S)
        rates.update({k: max(v, rates[k]) for k, v in again.items()})
        diag.update(diag2)
    fixes = []
    for name, topic, _, _, expected, fraction, fix in table:
        hz = rates[name]
        ok = hz >= fraction*expected
        print(f'  {"OK  " if ok else "DOWN"}  {name}: {hz:.1f} Hz (expected ~{expected}; {topic})')
        if not ok:
            fixes.append(fix)
    for r in ('blue', 'silver'):
        for part, fix in (('command_guard', f'restart {r}'), ('fabric_cbf_bridge', 'bridges')):
            message = diag.get((r, part))
            print(f'  {"OK  " if message else "DOWN"}  {r} {part.replace("_", " ")}: {message or "no diagnostics"}')
            if not message:
                fixes.append(fix)
    node.destroy_node()
    rclpy.shutdown()
    for fix in dict.fromkeys(fixes):
        print(f'FIX {fix}')
    return 1 if fixes else 0


if __name__ == '__main__':
    sys.exit(main())
