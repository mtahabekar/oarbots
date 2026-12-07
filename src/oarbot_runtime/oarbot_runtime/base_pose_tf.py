"""Live world -> base_link for a Dingo that moves during a fabric run (bridge base_mode: split).

The cell's calibration (experiments/hardware/cell/calibration.yaml) holds each parked base's pose, measured
from the overhead roof markers. While the bases stay parked that pose is published as a static transform.
When the bridge moves the base, this node publishes instead

    world -> base_link(t) = park pose  o  odom(anchor)^-1  o  odom(t)

i.e. the calibrated park pose carried along by the Dingo's own odometry (wheel + IMU EKF) since the anchor,
the usual map -> odom -> base_link arrangement of REP 105 with the overhead calibration as the map fix.
The anchor is taken from the first odometry message, and again on `~/reanchor` (std_msgs/Empty): park the
base on its calibrated pose first (scripts/hw/park_drive.py, ~5 mm), then re-anchor. Drift is checked
against the overhead markers with `fabric_run.sh bases` before and after a run.

Run it on the robot's helper in the robot namespace, with the calibration publisher told to leave this
robot's base_link out of /tf_static (fabric_sim_cell calibration_publisher `dynamic_children`).
"""
from math import atan2, cos, sin
from pathlib import Path

import rclpy
import rclpy.executors
import yaml
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Empty
from tf2_ros import TransformBroadcaster


def yaw_of(q):
    return atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def compose(a, b):
    """Planar poses (x, y, yaw): a o b."""
    return (a[0]+cos(a[2])*b[0]-sin(a[2])*b[1], a[1]+sin(a[2])*b[0]+cos(a[2])*b[1], a[2]+b[2])


def inverse(a):
    c, s = cos(a[2]), sin(a[2])
    return (-c*a[0]-s*a[1], s*a[0]-c*a[1], -a[2])


def park_pose(calibration, world, child):
    for t in calibration.get('transforms', []):
        if t.get('parent') == world and t.get('child') == child:
            x, y, z = t['translation']
            qx, qy, qz, qw = t['rotation_xyzw']
            return (x, y, atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))), z
    raise ValueError(f'No {world} -> {child} transform in the calibration')


class BasePoseTf(Node):
    def __init__(self):
        super().__init__('base_pose_tf')
        prefix = self.get_namespace().strip('/')
        if not prefix:
            raise ValueError('Run base_pose_tf in the robot namespace')
        param = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.world = param('world_frame', 'world')
        self.child = param('base_frame', prefix+'/base_link')
        path = param('calibration_file', '')
        if not path:
            raise ValueError('calibration_file is required (the cell calibration with the parked base poses)')
        self.park, self.z = park_pose(yaml.safe_load(Path(path).read_text()), self.world, self.child)
        self.anchor = None
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(Odometry, param('odom_topic', 'dingo/platform/odom/filtered'), self.odometry,
                                 qos_profile_sensor_data)
        self.create_subscription(Empty, '~/reanchor', self.reanchor, 1)
        self.get_logger().info(f'{self.world} -> {self.child}: park pose {self.park} carried by odometry')

    def reanchor(self, _):
        self.anchor = None
        self.get_logger().warn('re-anchoring at the calibrated park pose on the next odometry message')

    def odometry(self, msg):
        p = msg.pose.pose
        odom = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.anchor is None:
            self.anchor = inverse(odom)
        x, y, yaw = compose(self.park, compose(self.anchor, odom))
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = msg.header.stamp, self.world, self.child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, self.z
        t.transform.rotation.z, t.transform.rotation.w = sin(yaw/2), cos(yaw/2)
        self.broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = BasePoseTf()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
