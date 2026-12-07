"""Split one grip velocity between the Kinova arm and the Dingo base (pure logic, no ROS).

Follows the lab's legacy velocity splitter (rpiRobotics/Assistive-Robotics,
src/assistive_controllers/vel_splitter_docs/vel_splitter.py, C.-L. E. Lu): a weighted least-squares split

    min  w_arm |v_arm|^2 + w_base |v_base|^2    subject to  v_arm + v_base = v

whose weights depend on how far the grip is from a comfortable point of the arm. Near that point the arm
does (almost) everything; as the grip approaches a sphere of radius R around it the base takes over; moving
back toward the point is left to the arm. The legacy weight law is kept:

    w_r = log2(R - r) + 3 - log2(R)        (w_r = 3 when the motion is inward)
    w_base / w_arm = 10^w_r

With equal-weighted axes the QP has the closed form v_base = w_arm / (w_arm + w_base) v. Differences from
the legacy node, for this cell:
- The base is a holonomic Dingo-O with no support lift: it takes only the horizontal part, and holds its
  heading (a small yaw correction toward the heading at arming); vertical motion stays with the arm.
- r is the horizontal distance, in the base frame, of the grip from where it was at arming (the grasp pose,
  which is the arm's chosen working pose), instead of a fixed point in the arm frame.
- The arm is commanded relative to the base it sits on: v_arm = v - v_base_measured (odometry), so the grip
  keeps its world velocity while the base accelerates or lags its command.
This is the macro-mini division of motion (a slow, large-range carrier and a fast, small-range manipulator).
"""
from math import atan2, cos, isfinite, log2, sin, sqrt


def wrap(angle):
    return atan2(sin(angle), cos(angle))


class BaseSplit:
    def __init__(self, radius_m=.2, max_base_speed=.15, yaw_gain=1., max_yaw_rate=.2, inward_weight=3.):
        if not (radius_m > .02 and max_base_speed > 0 and yaw_gain >= 0 and max_yaw_rate > 0):
            raise ValueError('Invalid base split settings')
        self.radius, self.max_speed, self.yaw_gain, self.max_yaw_rate = radius_m, max_base_speed, yaw_gain, max_yaw_rate
        self.inward_weight = inward_weight
        self.center = self.yaw0 = None

    def arm(self, grip_in_base, yaw):
        """Remember the grip's position in the base frame and the base heading at arming."""
        self.center, self.yaw0 = tuple(grip_in_base[:2]), float(yaw)

    def disarm(self):
        self.center = self.yaw0 = None

    def base_share(self, grip_in_base, velocity_in_base):
        """Fraction (0..1) of the horizontal grip velocity given to the base."""
        if self.center is None:
            return 0.
        dx, dy = grip_in_base[0]-self.center[0], grip_in_base[1]-self.center[1]
        r = sqrt(dx*dx+dy*dy)
        R = self.radius
        inward = dx*velocity_in_base[0]+dy*velocity_in_base[1] < 0
        if inward:
            wr = self.inward_weight
        else:
            wr = log2(max(R-min(r, R-.01), 1e-6))+3-log2(R)
        w_arm, w_base = (.01, .01*10**wr) if wr >= 0 else (.01/10**wr, .01)
        return w_arm/(w_arm+w_base)

    def split(self, velocity_world, grip_world, base_xy_world, base_yaw):
        """World grip velocity (3) -> (base command in the base frame: vx, vy, wz; base share).

        `grip_world`, `base_xy_world`, `base_yaw`: the grip and the base pose now (world, from TF)."""
        if self.center is None or not all(isfinite(v) for v in (*velocity_world, *grip_world, *base_xy_world, base_yaw)):
            return (0., 0., 0.), 0.
        c, s = cos(base_yaw), sin(base_yaw)
        to_base = lambda x, y: (c*x+s*y, -s*x+c*y)  # noqa: E731  world -> base (planar)
        gx, gy = to_base(grip_world[0]-base_xy_world[0], grip_world[1]-base_xy_world[1])
        vx, vy = to_base(velocity_world[0], velocity_world[1])
        share = self.base_share((gx, gy), (vx, vy))
        bx, by = share*vx, share*vy
        speed = sqrt(bx*bx+by*by)
        if speed > self.max_speed:
            bx, by = bx*self.max_speed/speed, by*self.max_speed/speed
        wz = max(-self.max_yaw_rate, min(self.max_yaw_rate, -self.yaw_gain*wrap(base_yaw-self.yaw0)))
        return (bx, by, wz), share


def base_velocity_world(odom_linear_base, odom_angular_z, base_yaw, grip_world, base_xy_world):
    """Velocity (world, 3) the base gives the grip: its translation plus its turn about the base origin."""
    c, s = cos(base_yaw), sin(base_yaw)
    vx = c*odom_linear_base[0]-s*odom_linear_base[1]
    vy = s*odom_linear_base[0]+c*odom_linear_base[1]
    rx, ry = grip_world[0]-base_xy_world[0], grip_world[1]-base_xy_world[1]
    return (vx-odom_angular_z*ry, vy+odom_angular_z*rx, 0.)
