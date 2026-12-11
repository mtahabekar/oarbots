#!/usr/bin/env python3
"""Start the closed loop at the first deadman press, for an operator who cannot see the screen.

`fabric_run.sh go` runs this after starting the twin (commands off). It disarms both bridges and keeps
commands off, then waits. The laptop speaks (spd-say):
  - "twin ready" once the twin follows the measured grips (and what it waits for, every 30 s, until then);
  - the first deadman press while the twin is ready starts everything (2026-12-07): the twin and the estimator
    are thrown away and built again from that moment ("starting"), so the hand matching and settling before
    the press never reach them; once the new twin follows the grips, commands go on (formation captured then)
    and both bridges arm: "commands on". Pressing the deadman off before that cancels; no rebuild in
    RESPAWN_TIMEOUT_SEC says why and waits for the next press;
  - a press while the twin is not ready does nothing but say why;
  - after that, "moving" / "stopped" at each press (toggle deadman since 2026-11-21: press once to stop, once to
    resume), and any bridge that stops, with its reason.
Ctrl+C (or the end of --seconds): commands off, bridges disarmed. Events go to <run_dir>/auto_start.log.
    python3 scripts/hw/auto_start.py [--run-dir DIR] [--seconds 1800] [--quiet]
"""
import argparse
import signal
import subprocess
import time
from pathlib import Path

import rclpy
import rclpy.signals
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from std_msgs.msg import Bool, String

READY = 'twin following the measured grips'
ROBOTS = ('blue', 'silver')
RESPAWN_TOPIC = '/fabric/respawn'
RESPAWN_TIMEOUT_SEC = 8.
ENABLE_TIMEOUT_SEC = 15.   # after the rebuild: grips must be measured by the restarted estimate before the twin enables


class AutoStart(Node):
    def __init__(self, log, quiet, cue_seconds=120.):
        super().__init__('fabric_auto_start')
        self.log, self.quiet = log, quiet
        # One spoken cue after this much motion (deadman on), for the E3/E4 protocol (2026-11-21: run 1 ended at 88 s)
        self.cue_seconds, self.moved, self.moving_since, self.cued = cue_seconds, 0., None, False
        self.enable_pub = self.create_publisher(Bool, '/fabric/twin/enable_commands', 1)
        self.arm_pubs = {r: self.create_publisher(Bool, f'/oarbot_{r}/fabric_cbf/arm', 1) for r in ROBOTS}
        self.twin, self.twin_seen, self.bridges = '', 0., {}
        # Commands are ON only when the twin says so (9 Dec live_095603: one enable 1.1 s after the respawn was refused,
        # "a grip is not measured now", yet "commands ON" was announced and the arms never moved).
        self.twin_enabled, self.enabling, self.last_enable = False, None, 0.   # enabling: monotonic time the enable requests started
        self.deadman, self.started = None, False
        self.twin_spawns, self.spawning = 0, None   # (monotonic press time, the twin's spawn count to wait for)
        self.respawn_pub = self.create_publisher(String, RESPAWN_TOPIC, 1)
        self.last_wait_say = 0.
        # Guard mode per robot. The tablet sends fabric_cbf only while the deadman is on, so the Fabric Follow toggle
        # can be judged only during motion (live_145805, 8 Dec: toggle off after a tablet restart, arms did not move).
        self.guard_mode, self.mode_warned = {}, False
        self.create_subscription(DiagnosticArray, '/fabric/twin/status', self.on_twin, 10)
        for r in ROBOTS:
            self.create_subscription(DiagnosticArray, f'/oarbot_{r}/diagnostics', lambda m, r=r: self.on_bridge(r, m), 10)
        self.create_subscription(Bool, '/tablet_gui/deadman', self.on_deadman, 10)
        self.create_timer(1., self.tick)

    def event(self, text, say=None):
        line = f'{time.strftime("%H:%M:%S")} {text}'
        print(line, flush=True)
        with self.log.open('a') as f:
            f.write(line + '\n')
        if say and not self.quiet:
            subprocess.Popen(['spd-say', '-r', '-10', say], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def send(self, enable):
        """Commands on/off and the bridges armed/disarmed, sent a few times (single messages can be missed)."""
        for _ in range(5):
            self.enable_pub.publish(Bool(data=enable))
            for pub in self.arm_pubs.values():
                pub.publish(Bool(data=enable))
            time.sleep(.1)

    def ready(self):
        return self.twin == READY and time.monotonic() - self.twin_seen < 3.

    def on_twin(self, msg):
        for s in msg.status:
            values = {kv.key: kv.value for kv in s.values}
            if 'spawns' in values:
                self.twin_spawns = int(values['spawns'])
            if 'commands_enabled' in values:
                self.twin_enabled = values['commands_enabled'] == 'True'
            if s.message != self.twin:
                ready_say = ('twin ready. The deadman is on: press it once to turn it off, then once to start'
                             if self.deadman else 'twin ready. Press the deadman once when you hold the sheet')
                self.event(f'twin: {s.message}', ready_say if s.message == READY and not self.started and self.spawning is None else None)
            self.twin, self.twin_seen = s.message, time.monotonic()
        if self.spawning is not None and self.twin_spawns >= self.spawning[1] and self.ready():
            took = time.monotonic() - self.spawning[0]
            self.spawning = None
            self.enabling = time.monotonic()
            self.event(f'twin rebuilt {took:.1f} s after the press: enabling commands (waiting for the twin to confirm)')
            self.last_enable = time.monotonic()
            self.send(True)
        if self.enabling is not None:
            if self.twin_enabled:
                waited = time.monotonic() - self.enabling
                self.enabling = None
                self.started = True
                self.moving_since = time.monotonic()
                self.event(f'commands ON (twin confirmed after {waited:.1f} s), bridges armed (formation captured now)',
                           'commands on')
            elif time.monotonic() - self.enabling > ENABLE_TIMEOUT_SEC:
                self.enabling = None
                self.send(False)
                self.event(f'twin did not enable commands in {ENABLE_TIMEOUT_SEC:.0f} s ({self.twin}); see compute.log. '
                           'Press the deadman off, then on, to retry', 'not started. Commands were refused.')
            elif self.deadman and time.monotonic() - self.last_enable > 1.:
                self.last_enable = time.monotonic()
                self.send(True)   # refused while a grip is not measured yet: ask again until it is

    def on_bridge(self, robot, msg):
        for s in msg.status:
            if s.name.endswith('command_guard'):
                self.guard_mode[robot] = {k.key: k.value for k in s.values}.get('mode')
            if not s.name.endswith('fabric_cbf_bridge') or self.bridges.get(robot) == s.message:
                continue
            old, self.bridges[robot] = self.bridges.get(robot), s.message
            stopped = self.started and old is not None and s.message != 'Following the fabric twin'
            self.event(f'{robot} bridge: {s.message}', f'{robot} stopped. {s.message}' if stopped else None)

    def on_deadman(self, msg):
        pressed, was = bool(msg.data), self.deadman
        self.deadman = pressed
        if was is None or pressed == was:
            return
        if not pressed and self.enabling is not None:
            self.enabling = None
            self.send(False)
            self.event('deadman off before commands were enabled: start cancelled, press again when ready', 'cancelled')
        elif not pressed and self.spawning is not None:
            self.spawning = None
            self.event('deadman off before the twin was rebuilt: start cancelled, press again when ready', 'cancelled')
        elif pressed and not self.started and self.enabling is None:
            if self.ready():
                self.spawning = (time.monotonic(), self.twin_spawns + 1)
                for _ in range(3):
                    self.respawn_pub.publish(String(data='first deadman press'))
                self.event('deadman pressed: twin and estimator restart from now', 'starting')
            else:
                why = self.twin or 'no twin status'
                self.event(f'deadman pressed, twin not ready: {why}', f'not ready. {why}')
        elif self.started:
            # toggle deadman (2026-11-21): each press switches between moving and stopped
            if pressed:
                self.moving_since = time.monotonic()
            elif self.moving_since is not None:
                self.moved += time.monotonic() - self.moving_since
                self.moving_since = None
            self.event('deadman ' + ('on: moving' if pressed else 'off: arms stopped') + f' ({self.motion():.0f} s of motion)',
                       'moving' if pressed else 'stopped')

    def motion(self):
        return self.moved + (time.monotonic() - self.moving_since if self.moving_since is not None else 0.)

    def tick(self):
        if self.started and self.moving_since is not None and time.monotonic() - self.moving_since > 1.5:
            off = [r for r in ROBOTS if self.guard_mode.get(r) != 'fabric_cbf']
            if off and not self.mode_warned:
                self.mode_warned = True
                self.event(f'{" and ".join(off)}: guard not in Fabric Follow while the deadman is on (modes '
                           f'{[self.guard_mode.get(r) for r in off]}): Fabric Follow (CBF) Enabled on the tablet for it',
                           f'Fabric Follow is off for {" and ".join(off)}.')
        elif self.moving_since is None:
            self.mode_warned = False
        if self.spawning is not None and time.monotonic() - self.spawning[0] > RESPAWN_TIMEOUT_SEC:
            self.spawning = None
            self.event(f'twin not rebuilt in {RESPAWN_TIMEOUT_SEC:.0f} s: {self.twin}. Press the deadman off, then on, to retry',
                       f'not started. {self.twin}')
        if self.cue_seconds > 0 and not self.cued and self.motion() >= self.cue_seconds:
            self.cued = True
            self.event(f'{self.cue_seconds:.0f} s of motion', 'Two minutes. Press the deadman to end.'
                       if self.cue_seconds == 120 else f'{self.cue_seconds:.0f} seconds. Press the deadman to end.')
        if not self.started and self.spawning is None and not self.ready() and time.monotonic() - self.last_wait_say > 30.:
            self.last_wait_say = time.monotonic()
            self.event(f'waiting: {self.twin or "no twin status yet"}', 'waiting for the twin')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--run-dir', default='.')
    ap.add_argument('--seconds', type=float, default=1800.)
    ap.add_argument('--quiet', action='store_true', help='no speech')
    ap.add_argument('--cue-seconds', type=float, default=120., help='say when this much motion is done (0: never)')
    a = ap.parse_args()
    # A closed terminal (SIGHUP) or a kill (SIGTERM) ends it like Ctrl+C: commands off, bridges disarmed. The 12:46 and
    # 13:48 runs of 2026-11-19 ended without that and left bridges armed.
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = AutoStart(Path(a.run_dir) / 'auto_start.log', a.quiet, a.cue_seconds)
    node.send(False)
    node.event('commands off, bridges disarmed; waiting for the twin and the first deadman press')
    end = time.monotonic() + a.seconds
    try:
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.send(False)
        node.event('end: commands off, bridges disarmed', 'commands off')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
