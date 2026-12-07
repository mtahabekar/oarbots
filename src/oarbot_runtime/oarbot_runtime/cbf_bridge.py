"""Pure logic of the fabric-CBF bridge: frame conversion and independent stops. No ROS.

The fabric twin publishes a world-frame velocity for this robot's grip. The bridge runs on the
robot's own computer, next to the command guard, and turns that into the arm command the guard
accepts. It also decides, from what this computer measures itself, whether the arm may follow
the twin at all. A stop latches: it is cleared only by an explicit re-arm, never by the
condition going away.
"""
from math import isfinite, sqrt


def norm(v):
    return sqrt(sum(x*x for x in v))


class CbfBridge:
    def __init__(self, max_speed=.1, command_timeout=.1, force_limit_n=6., force_timeout=.25,
                 workspace_min=(-1e9, -1e9, -1e9), workspace_max=(1e9, 1e9, 1e9), pose_timeout=.25,
                 require_force=True, force_window=.25, workspace_margin=.02, workspace_stop=True, workspace_gain=0.):
        values = [max_speed, command_timeout, force_limit_n, force_timeout, pose_timeout, force_window, workspace_margin,
                  workspace_gain, *workspace_min, *workspace_max]
        if (not all(isfinite(v) for v in values)
                or min(max_speed, command_timeout, force_timeout, pose_timeout, force_window) <= 0
                or force_limit_n < 0 or workspace_margin < 0 or workspace_gain < 0
                or any(a >= b for a, b in zip(workspace_min, workspace_max))):
            raise ValueError('Invalid fabric CBF bridge limits')
        self.max_speed, self.command_timeout = max_speed, command_timeout
        self.force_limit, self.force_timeout, self.pose_timeout = force_limit_n, force_timeout, pose_timeout
        self.workspace = tuple(workspace_min), tuple(workspace_max)
        # The force stop compares the mean over force_window seconds: the raw wrist force swings
        # +/-4 N (peaks 10 N and more) for milliseconds when the arm jerks into motion.
        self.force_window, self.force_samples = force_window, []
        # At a face of the workspace box the bridge holds motion further out and passes the rest; it
        # stops only workspace_margin beyond the box, unless workspace_stop is false: then the box is a wall
        # only (never a stop, and arming is allowed outside it; motion back inside passes). workspace_gain > 0
        # makes the wall predictive: the outward speed is at most gain x the distance left to the face, so
        # the arm's response lag carries it less far past the face. 0: full speed up to the face.
        self.workspace_margin, self.workspace_stop, self.workspace_gain = workspace_margin, bool(workspace_stop), workspace_gain
        # force_limit_n 0: the wrist force is read (and reported) but never stops the arm.
        # False only for an arm without a wrist sensor: it then arms and runs on pose alone, and the
        # force stop applies only if a fresh force exists at arming.
        self.require_force = bool(require_force)
        self.command = self.force = self.baseline = self.pose = None
        self.tripped = 'not armed'

    # ---------------------------------------------------------------- inputs (times: monotonic seconds)
    def command_update(self, linear_world, sent_age, now):
        """A world-frame grip velocity from the twin, `sent_age` seconds old by its own stamp."""
        if len(linear_world) != 3 or not all(isfinite(v) for v in linear_world) or not isfinite(sent_age):
            self.trip('invalid command from the twin')
            return
        if not -.05 <= sent_age <= self.command_timeout:
            return  # a late command is not a command; the output falls to zero when none is fresh
        self.command = (tuple(linear_world), now)

    def force_update(self, force, now):
        """Compensated wrist force (N), any fixed frame: only the change in magnitude is used."""
        if len(force) != 3 or not all(isfinite(v) for v in force):
            self.trip('invalid wrist force')
            return
        self.force = (tuple(force), now)
        self.force_samples = [(t, f) for t, f in self.force_samples if now-t <= self.force_window] + [self.force[::-1]]
        if self.force_limit > 0 and self.baseline is not None and self.force_change() > self.force_limit:
            self.trip(f'wrist force changed by more than {self.force_limit:.0f} N')

    def force_change(self):
        """Change of the windowed wrist force since arming (N), or None when not armed with a force."""
        if self.baseline is None or not self.force_samples:
            return None
        return norm([a-b for a, b in zip(self.mean_force(), self.baseline)])

    def mean_force(self):
        n = len(self.force_samples)
        return tuple(sum(f[i] for _, f in self.force_samples)/n for i in range(3))

    def inside(self, tool, margin):
        low, high = self.workspace
        return all(a-margin <= x <= b+margin for x, a, b in zip(tool, low, high))

    def pose_update(self, tool_world, rotation_command_from_world, now):
        """Tool position in the world and the 3x3 rotation taking world vectors into the frame the
        arm driver expects (row-major nested lists)."""
        self.pose = (tuple(tool_world), [tuple(row) for row in rotation_command_from_world], now)
        if self.workspace_stop and not self.inside(tool_world, self.workspace_margin):
            self.trip('tool left the workspace box')

    # ---------------------------------------------------------------- arming
    def trip(self, reason):
        if not self.tripped:
            self.tripped = reason

    def rearm(self, now):
        """Arm, taking the current wrist force as the baseline. Refused without fresh inputs."""
        force_fresh = self.force is not None and now-self.force[1] <= self.force_timeout
        if self.require_force and not force_fresh:
            self.tripped = 'cannot arm: no fresh wrist force'
        elif self.pose is None or now-self.pose[2] > self.pose_timeout:
            self.tripped = 'cannot arm: no fresh tool pose'
        else:
            if self.workspace_stop and not self.inside(self.pose[0], self.workspace_margin):
                self.tripped = 'cannot arm: tool outside the workspace box'
            else:
                self.baseline, self.tripped = (self.mean_force() if force_fresh else None), ''
        return not self.tripped

    def disarm(self):
        self.tripped, self.baseline = 'not armed', None

    # ---------------------------------------------------------------- output
    def output(self, now):
        """Six arm velocity components in the driver's frame (angular always zero)."""
        return self.to_command_frame(self.output_world(now))

    def to_command_frame(self, linear_world):
        """World linear velocity -> the six components the arm driver takes (angular zero)."""
        if self.pose is None or not any(linear_world):
            return (0.,)*6
        rotation = self.pose[1]
        return tuple(sum(rotation[i][j]*linear_world[j] for j in range(3)) for i in range(3))+(0., 0., 0.)

    def output_world(self, now):
        """The grip velocity to deliver (world, m/s) after the stops, the walls and the speed cap; zero if none."""
        zero = (0.,)*3
        if self.tripped:
            return zero
        if self.require_force and (self.force is None or now-self.force[1] > self.force_timeout):
            self.trip('wrist force went stale')
            return zero
        if self.pose is None or now-self.pose[2] > self.pose_timeout:
            self.trip('tool pose went stale')
            return zero
        if self.command is None or now-self.command[1] > self.command_timeout:
            return zero  # no fresh command: hold still, stay armed
        linear, (tool, (low, high)) = self.command[0], (self.pose[0], self.workspace)
        # Soft edge: drop the components that would carry the tool further out of the box; with a gain, slow
        # the outward component down to zero at the face.
        def wall(v, x, a, b):
            if (x >= b and v > 0) or (x <= a and v < 0):
                return 0.
            if self.workspace_gain > 0:
                room = b-x if v > 0 else x-a
                return max(-self.workspace_gain*room, min(self.workspace_gain*room, v))
            return v
        linear = tuple(wall(v, x, a, b) for v, x, a, b in zip(linear, tool, low, high))
        speed = norm(linear)
        scale = min(1., self.max_speed/speed) if speed else 1.
        return tuple(scale*v for v in linear)
