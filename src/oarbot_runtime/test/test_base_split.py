from math import pi

import pytest

from oarbot_runtime.base_split import BaseSplit, base_velocity_world


def armed(yaw=pi/2):
    s = BaseSplit(radius_m=.2, max_base_speed=.15)
    s.arm((.5, 0.), yaw)            # grip 50 cm ahead of the base at arming
    return s


def test_near_the_working_pose_the_arm_does_nearly_everything():
    s = armed(0.)
    (bx, by, wz), share = s.split((.1, 0., 0.), (.52, 0., 1.), (0., 0.), 0.)
    assert share < .01 and abs(bx) < 1e-3 and wz == 0.


def test_the_base_takes_over_toward_the_radius_and_never_moves_vertically_or_inward():
    s = armed(0.)
    shares = [s.split((.1, 0., 0.), (.5+r, 0., 1.), (0., 0.), 0.)[1] for r in (.0, .1, .17, .19)]
    assert shares == sorted(shares) and shares[-1] > .9
    assert s.split((0., 0., .1), (.69, 0., 1.), (0., 0.), 0.)[0][:2] == pytest.approx((0., 0.))   # vertical: arm
    assert s.split((-.1, 0., 0.), (.69, 0., 1.), (0., 0.), 0.)[1] < .01                          # inward: arm


def test_base_command_is_in_the_base_frame_capped_and_holds_the_heading():
    s = armed(pi/2)                                     # base facing world +y
    (bx, by, wz), share = s.split((0., .5, 0.), (0., .5+.19, 1.), (0., 0.), pi/2+.1)
    assert share > .5 and bx > 0 and abs(by) < abs(bx)  # world +y is the base's forward (x)
    assert (bx**2+by**2)**.5 <= .15+1e-9
    assert wz < 0                                       # turning back toward the heading at arming


def test_unarmed_split_does_nothing():
    assert BaseSplit().split((.1, 0., 0.), (.5, 0., 1.), (0., 0.), 0.) == ((0., 0., 0.), 0.)


def test_base_motion_seen_at_the_grip():
    v = base_velocity_world((.1, 0.), 0., pi/2, (0., .5, 1.), (0., 0.))   # forward = world +y
    assert v == pytest.approx((0., .1, 0.), abs=1e-12)
    v = base_velocity_world((0., 0.), .2, 0., (.5, 0., 1.), (0., 0.))      # turning: grip moves sideways
    assert v == pytest.approx((0., .1, 0.), abs=1e-12)
