"""RViz only: draw a gripper closed whose driver reports it open (2026-11-21, user: Blue's gripper does not work, its
fingers are closed on the sheet, but its driver reports 0 = open, so RViz showed them open).

The robot's own joint states and TF are not touched (bags, `fabric_run.sh check` and MoveIt keep reading the driver).
This node republishes the robot's description for RViz with the six finger links renamed (prefix `rviz_closed/`) and
their joints fixed, and places those renamed links with one static transform each at the closed angles, on the real
wrist link (j2n6s300_link_6), so they follow the arm through TF. Default angles: Silver's closed fingers on the sheet
(live_140423: 1.416, 1.541, 1.526 rad; tips 0). RViz's robot display reads /rviz/<robot>/robot_description.
"""
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster

PREFIX = 'rviz_closed/'


def rotation(axis, angle):
    a = np.asarray(axis, float); a /= np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3)+np.sin(angle)*k+(1-np.cos(angle))*k@k


def rpy(r, p, y):     # URDF: fixed-axis roll, pitch, yaw = Rz(y) Ry(p) Rx(r)
    return rotation([0, 0, 1], y)@rotation([0, 1, 0], p)@rotation([1, 0, 0], r)


def quaternion(R):
    w = np.sqrt(max(0., 1+R[0, 0]+R[1, 1]+R[2, 2]))/2
    x = np.sqrt(max(0., 1+R[0, 0]-R[1, 1]-R[2, 2]))/2
    y = np.sqrt(max(0., 1-R[0, 0]+R[1, 1]-R[2, 2]))/2
    z = np.sqrt(max(0., 1-R[0, 0]-R[1, 1]+R[2, 2]))/2
    return (np.copysign(x, R[2, 1]-R[1, 2]), np.copysign(y, R[0, 2]-R[2, 0]), np.copysign(z, R[1, 0]-R[0, 1]), w)


def closed_description(urdf, fingers, tips):
    """(modified URDF text, [(parent, child, xyz, quaternion)]) with every *joint_finger_<k> / *joint_finger_tip_<k>
    at the given angle; finger links renamed with PREFIX."""
    root = ET.fromstring(urdf)
    joints = [j for j in root.findall('joint') if 'joint_finger' in j.get('name', '')]
    renamed = {j.find('child').get('link') for j in joints}
    for link in root.findall('link'):
        if link.get('name') in renamed:
            link.set('name', PREFIX+link.get('name'))
    transforms = []
    for j in joints:
        name = j.get('name')
        k = int(name[-1])-1
        angle = (tips if '_tip_' in name else fingers)[k]
        o = j.find('origin')
        xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
        R = rpy(*[float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()])
        a = j.find('axis')
        R = R@rotation([float(v) for v in (a.get('xyz') if a is not None else '1 0 0').split()], angle)
        parent, child = j.find('parent'), j.find('child')
        if parent.get('link') in renamed:
            parent.set('link', PREFIX+parent.get('link'))
        child.set('link', PREFIX+child.get('link'))
        j.set('type', 'fixed')
        transforms.append((parent.get('link'), child.get('link'), xyz, quaternion(R)))
    return ET.tostring(root, encoding='unicode'), transforms


class ClosedFingers(Node):
    def __init__(self):
        super().__init__('closed_fingers')
        self.robot = self.declare_parameter('robot', 'oarbot_blue').value
        self.fingers = list(self.declare_parameter('fingers', [1.416, 1.541, 1.526]).value)
        self.tips = list(self.declare_parameter('tips', [0., 0., 0.]).value)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(String, f'/rviz/{self.robot}/robot_description', latched)
        self.tf = StaticTransformBroadcaster(self)
        self.create_subscription(String, f'/{self.robot}/robot_description', self.on_description, latched)

    def on_description(self, msg):
        text, transforms = closed_description(msg.data, self.fingers, self.tips)
        out = []
        for parent, child, xyz, q in transforms:
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = parent, child
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
            out.append(t)
        self.tf.sendTransform(out)
        self.pub.publish(String(data=text))
        self.get_logger().info(f'{self.robot}: {len(transforms)} finger links drawn closed in RViz '
                               f'(fingers {self.fingers}, tips {self.tips}; joint states untouched)')


def main():
    rclpy.init()
    node = ClosedFingers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
