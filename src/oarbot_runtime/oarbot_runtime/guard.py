"""Deterministic watchdog state machine; times are monotonic seconds."""
from math import isfinite, sqrt


def limited(values, linear_limit, angular_limit):
    if len(values) != 6 or not all(isfinite(v) for v in values):
        raise ValueError('Velocity must have six finite components')
    result = []
    for vector, limit in ((values[:3], linear_limit), (values[3:], angular_limit)):
        norm = sqrt(sum(v*v for v in vector))
        scale = min(1.0, limit / norm) if norm else 1.0
        result.extend(v * scale for v in vector)
    return tuple(result)


# 'fabric_cbf': arm velocities from the fabric twin's sensitivity CBF, through fabric_cbf_bridge.
MODES = ('disabled', 'teleop', 'admittance', 'fabric_cbf')


class Guard:
    def __init__(self, timeout=0.25, command_timeout=0.15, hold_fingers=None):
        if not all(isfinite(v) and v > 0 for v in (timeout, command_timeout)):
            raise ValueError('Timeouts must be finite and positive')
        if hold_fingers is not None and not (isfinite(hold_fingers) and 0. <= hold_fingers <= 100.):
            raise ValueError('hold_fingers must be a closure percentage in 0..100')
        self.hold_fingers = None if hold_fingers is None else float(hold_fingers)
        self.timeout, self.command_timeout = timeout, command_timeout
        self.deadman, self.estop = False, True
        self.deadman_time = self.estop_time = float('-inf')
        self.mode, self.base_enabled = 'disabled', False
        self.mode_time = self.base_time = float('-inf')
        self.armed = self.release_seen = False
        self.commands = {}
        self.unattended_last, self.unattended_latched = float('-inf'), False

    def deadman_update(self, value, now):
        self.deadman, self.deadman_time = bool(value), now
        # A fresh release with a fresh disengaged stop is required after loss/stop.
        if not value and not self.estop and 0 <= now-self.estop_time <= self.timeout:
            self.release_seen = True
        if not value:
            self.armed = False
            # the tablet repeats "off" at 50 Hz: that must not wipe an unattended move's command (live 2026-12-08 18:36:
            # Silver followed a quarter of its command and aborted)
            self.commands = {k: v for k, v in self.commands.items() if k == 'unattended'}
        else:   # a press stops an unattended move until its stream pauses (a new move)
            self.commands.pop('unattended', None)
            self.unattended_latched = True

    def estop_update(self, value, now):
        self.estop, self.estop_time = bool(value), now
        if value:
            self.trip()
            self.unattended_latched = True

    def trip(self):
        self.armed = self.release_seen = False
        self.commands.clear()

    def mode_update(self, mode, now):
        if mode not in MODES:
            mode = 'disabled'
        if mode != self.mode:
            self.commands.clear()
        self.mode, self.mode_time = mode, now

    def base_update(self, enabled, now):
        if enabled != self.base_enabled:
            self.commands.pop('base', None)
        self.base_enabled, self.base_time = bool(enabled), now

    def permitted(self, now):
        if self.estop or not all(0 <= now-t <= self.timeout for t in (self.deadman_time, self.estop_time)):
            self.trip()
            return False
        if not self.deadman:
            self.armed = False
            return False
        if self.release_seen:
            self.armed = True
        return self.armed

    def command(self, source, values, now, linear_limit, angular_limit):
        if not self.permitted(now):
            return
        try:
            self.commands[source] = (limited(values, linear_limit, angular_limit), now)
        except ValueError:
            self.trip()

    def joint_command(self, values, now, limit):
        """Joint velocities (6, the driver's units) for supervised joint-space moves such as the grasp
        approach. Accepted only while permitted; scaled so no joint exceeds `limit`; lapses like any command."""
        if not self.permitted(now):
            return
        if len(values) != 6 or not all(isfinite(v) for v in values):
            self.trip()
            return
        peak = max(abs(v) for v in values)
        scale = min(1.0, limit / peak) if peak else 1.0
        self.commands['joint'] = (tuple(v * scale for v in values), now)

    def unattended_ok(self, now):
        """Unattended joint moves (the return to the start pose after a run, user 2026-12-08): fresh tablet
        heartbeat, e-stop fresh and released, deadman OFF. Pressing the deadman is the stop."""
        return (not self.estop and not self.deadman
                and all(0 <= now-t <= self.timeout for t in (self.deadman_time, self.estop_time)))

    def unattended_joint_command(self, values, now, limit):
        """Joint velocities (6, deg/s) for an unattended move. Refused while the deadman is on; once refused
        (deadman pressed, e-stop, lost heartbeat) the move stays stopped until its stream pauses for over 1 s
        (a new move). Scaled so no joint exceeds `limit`; lapses like any command."""
        if now-self.unattended_last > 1.0:
            self.unattended_latched = False
        self.unattended_last = now
        if not self.unattended_ok(now) or self.unattended_latched:
            self.unattended_latched = True
            self.commands.pop('unattended', None)
            return
        if len(values) != 6 or not all(isfinite(v) for v in values):
            self.unattended_latched = True
            self.commands.pop('unattended', None)
            return
        peak = max(abs(v) for v in values)
        scale = min(1.0, limit / peak) if peak else 1.0
        self.commands['unattended'] = (tuple(v * scale for v in values), now)

    def unattended_output(self, now):
        """Unattended joint velocities to send this tick, or None (see unattended_joint_command)."""
        if not self.unattended_ok(now) or self.unattended_latched:
            self.commands.pop('unattended', None)
            return None
        values, stamp = self.commands.get('unattended', (None, float('-inf')))
        if values is None or not 0 <= now-stamp <= self.command_timeout:
            return None
        return values

    def joint_output(self, now):
        """Joint velocities to send this tick instead of a Cartesian command, or None. Only in the fabric_cbf
        mode (the tablet's Fabric Follow), with the deadman held and a fresh joint command. A fresh nonzero
        Cartesian fabric_cbf command at the same time is a controller conflict: trip."""
        if not self.permitted(now) or self.mode != 'fabric_cbf' or not 0 <= now-self.mode_time <= self.timeout:
            return None
        values, stamp = self.commands.get('joint', (None, float('-inf')))
        if values is None or not 0 <= now-stamp <= self.command_timeout:
            return None
        cart, cstamp = self.commands.get('fabric_cbf', ((0.,)*6, float('-inf')))
        if 0 <= now-cstamp <= self.command_timeout and any(cart):
            self.trip()
            return None
        return values

    def finger_output(self, now):
        """Finger closure (percent) to send with this tick's arm command, or None to leave the fingers as they
        are. With hold_fingers set, the fingers are driven to it only while the deadman is held and this robot
        is in the fabric_cbf mode (the deadman is shared by both robots): releasing it stops them where they
        are, and the driver's own start-up (which opens them) is never fought."""
        if self.hold_fingers is None or not self.permitted(now):
            return None
        return self.hold_fingers if self.mode == 'fabric_cbf' and 0 <= now-self.mode_time <= self.timeout else None

    def output(self, now):
        zero = (0.,)*6
        if not self.permitted(now):
            return zero, zero
        def get(source):
            values, stamp = self.commands.get(source, (zero, float('-inf')))
            return values if 0 <= now-stamp <= self.command_timeout else zero
        arm = get(self.mode) if self.mode != 'disabled' and 0 <= now-self.mode_time <= self.timeout else zero
        # In fabric_cbf mode the base follows the fabric bridge's split (commands/fabric_cbf/base), else teleop.
        source = 'fabric_cbf_base' if self.mode == 'fabric_cbf' else 'base'
        base = get(source) if self.base_enabled and 0 <= now-self.base_time <= self.timeout else zero
        return arm, base
