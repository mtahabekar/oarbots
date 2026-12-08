"""Run on each robot helper, next to the driver. This is not a hardware E-stop."""
from math import isfinite
from time import monotonic
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.duration import Duration
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import TwistStamped
from kinova_msgs.msg import JointVelocity, PoseVelocity, PoseVelocityWithFingers
from std_msgs.msg import Bool, String
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from oarbot_runtime.guard import Guard

FIELDS = ('twist_linear_x', 'twist_linear_y', 'twist_linear_z',
          'twist_angular_x', 'twist_angular_y', 'twist_angular_z')


class CommandGuard(Node):
    def __init__(self):
        super().__init__('command_guard')
        if self.get_namespace() == '/':
            raise ValueError('Run command_guard in the robot namespace')
        self.ambiguous = False
        # Finger closure (percent) to hold while the deadman is held; negative: never command the fingers.
        hold = float(self.declare_parameter('hold_fingers_percent', -1.0).value)
        self.guard = Guard(self.declare_parameter('heartbeat_timeout_sec', 0.25).value,
                           self.declare_parameter('command_timeout_sec', 0.15).value,
                           None if hold < 0 else hold)
        self.limits = [self.declare_parameter(name, value).value for name, value in (
            ('max_arm_linear_mps', 0.1), ('max_arm_angular_rps', 0.3),
            ('max_base_linear_mps', 0.15), ('max_base_angular_rps', 0.3))]
        # Joint-space moves (grasp approach), in the driver's units (deg/s): every joint at most this fast.
        self.joint_limit = float(self.declare_parameter('max_arm_joint_dps', 15.0).value)
        if not all(isfinite(v) and v > 0 for v in self.limits + [self.joint_limit]):
            raise ValueError('Speed limits must be finite and positive')
        qos = QoSProfile(depth=1, lifespan=Duration(seconds=self.guard.command_timeout))
        self.arm_pub = self.create_publisher(PoseVelocity, 'kinova/j2n6s300_driver/in/cartesian_velocity', qos)
        # Fingers travel in the same 100 Hz stream: with hold_fingers_percent set and the deadman held, each
        # tick's arm command goes out with the finger target (one stream, so the arm's trajectory FIFO never
        # gets a second source); otherwise the plain command leaves the fingers as they are (HAND_NOMOVEMENT).
        self.arm_fingers_pub = self.create_publisher(
            PoseVelocityWithFingers, 'kinova/j2n6s300_driver/in/cartesian_velocity_with_fingers', qos)
        # Joint commands replace that tick's Cartesian command (still one stream to the arm's FIFO).
        self.arm_joint_pub = self.create_publisher(JointVelocity, 'kinova/j2n6s300_driver/in/joint_velocity', qos)
        self.base_pub = self.create_publisher(TwistStamped, 'dingo/cmd_vel', qos)
        self.diagnostics_pub = self.create_publisher(DiagnosticArray, 'diagnostics', 10)
        self.create_subscription(Bool, '/tablet_gui/deadman', lambda m: self.guard.deadman_update(m.data, monotonic()), 1)
        self.create_subscription(Bool, '/tablet_gui/e_stop', lambda m: self.guard.estop_update(m.data, monotonic()), 1)
        self.create_subscription(String, 'control_mode', lambda m: self.guard.mode_update(m.data, monotonic()), 1)
        self.create_subscription(Bool, 'base_enable', lambda m: self.guard.base_update(m.data, monotonic()), 1)
        for source in ('teleop', 'admittance', 'fabric_cbf'):
            self.create_subscription(PoseVelocity, f'commands/{source}/arm',
                lambda m, source=source: self.guard.command(source, tuple(getattr(m, f) for f in FIELDS), monotonic(), *self.limits[:2]), qos)
        self.create_subscription(TwistStamped, 'commands/teleop/base', lambda m: self.base_command(m, 'base'), qos)
        # The fabric bridge's share of the grip motion for the Dingo (base_mode: split); used only in fabric_cbf mode.
        self.create_subscription(TwistStamped, 'commands/fabric_cbf/base', lambda m: self.base_command(m, 'fabric_cbf_base'), qos)
        self.create_subscription(JointVelocity, 'commands/joint/arm', lambda m: self.guard.joint_command(
            tuple(getattr(m, f'joint{i}') for i in range(1, 7)), monotonic(), self.joint_limit), qos)
        # Unattended joint moves (scripts/hw/grasp_joints.py --no-deadman: the return to the start pose after a run):
        # only with the deadman off, the e-stop released and the tablet heartbeat fresh; a deadman press stops them.
        self.create_subscription(JointVelocity, 'commands/joint_unattended/arm', lambda m: self.guard.unattended_joint_command(
            tuple(getattr(m, f'joint{i}') for i in range(1, 7)), monotonic(), self.joint_limit), qos)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.01, self.tick, clock=self.steady_clock)
        self.create_timer(0.5, self.diagnostics, clock=self.steady_clock)

    def base_command(self, msg, source='base'):
        stamp = rclpy.time.Time.from_msg(msg.header.stamp)
        age = (self.get_clock().now() - stamp).nanoseconds / 1e9
        if not 0 <= age <= self.guard.command_timeout:
            self.guard.commands.pop(source, None)
            return
        v = msg.twist
        expected_frame = self.get_namespace().strip('/') + '/base_link'
        if msg.header.frame_id != expected_frame or not all(isfinite(x) for x in (
                v.linear.x, v.linear.y, v.linear.z, v.angular.x, v.angular.y, v.angular.z)):
            self.guard.commands.pop(source, None)
            return
        # Dingo commands are planar and expressed in its base frame.
        values = (v.linear.x, v.linear.y, 0., 0., 0., v.angular.z)
        self.guard.command(source, values, monotonic(), *self.limits[2:])

    def tick(self):
        if self.ambiguous:
            self.guard.trip()
        now = monotonic()
        arm, base = self.guard.output(now)
        joints = self.guard.joint_output(now)
        if joints is None:
            joints = self.guard.unattended_output(now)
        fingers = self.guard.finger_output(now)
        if joints is not None:
            self.arm_joint_pub.publish(JointVelocity(**{f'joint{i}': v for i, v in enumerate(joints, 1)}))
        elif fingers is None:
            self.arm_pub.publish(PoseVelocity(**dict(zip(FIELDS, arm))))
        else:
            self.arm_fingers_pub.publish(PoseVelocityWithFingers(**dict(zip(FIELDS, arm)),
                                                                 fingers_closure_percentage=fingers))
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_namespace().strip('/') + '/base_link'
        msg.twist.linear.x, msg.twist.linear.y = base[:2]
        msg.twist.angular.z = base[5]
        self.base_pub.publish(msg)

    def diagnostics(self):
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        # Multiple controllers on a selected input are a configuration fault, not last-writer-wins.
        inputs = ('control_mode', 'base_enable', 'commands/teleop/arm', 'commands/admittance/arm', 'commands/fabric_cbf/arm',
                  'commands/teleop/base', 'commands/fabric_cbf/base', 'commands/joint/arm', 'commands/joint_unattended/arm')
        self.ambiguous = any(self.count_publishers(topic) > 1 for topic in inputs)
        if self.ambiguous:
            self.guard.trip()
        permitted = self.guard.permitted(monotonic()) and not self.ambiguous
        msg.status = [DiagnosticStatus(level=DiagnosticStatus.OK if permitted else DiagnosticStatus.WARN,
            name=self.get_namespace() + '/command_guard', hardware_id=self.get_namespace(),
            message='Multiple command publishers; resolve controller conflict' if self.ambiguous else
                    'Enabled' if permitted else 'Stopped; fresh heartbeat and deadman release/press required',
            values=[KeyValue(key='mode', value=self.guard.mode)])]
        self.diagnostics_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CommandGuard()
    try:
        rclpy.spin(node)
    finally:
        node.guard.trip()
        node.tick()
        node.destroy_node()
        rclpy.try_shutdown()
