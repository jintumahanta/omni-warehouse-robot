import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray
from tf2_ros import TransformBroadcaster

from omni_robot.kinematics import OmniKinematics


class KinematicsNode(Node):
    def __init__(self):
        super().__init__('kinematics_node')

        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('half_length', 0.15)
        self.declare_parameter('half_width', 0.15)
        self.declare_parameter('max_wheel_speed', 12.0)
        self.declare_parameter('cmd_timeout', 0.5)
        # use_sim=True: Gazebo owns /odom, /tf and /joint_states. This node then
        # feeds Gazebo (base_cmd_vel + wheel_*_cmd) and publishes its own pose
        # estimate on /odom_ideal so it can be compared with Gazebo's /odom.
        self.declare_parameter('use_sim', False)

        self.kin = OmniKinematics(
            self.get_parameter('wheel_radius').value,
            self.get_parameter('half_length').value,
            self.get_parameter('half_width').value,
        )
        self.max_w = self.get_parameter('max_wheel_speed').value
        self.timeout = self.get_parameter('cmd_timeout').value
        self.use_sim = self.get_parameter('use_sim').value

        self.cmd = (0.0, 0.0, 0.0)
        self.last_cmd_time = self.get_clock().now()
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.dt = 0.02          # 50 Hz

        # wheel joint angles, so the wheels spin in RViz
        self.wheel_names = ['wheel_fl_joint', 'wheel_fr_joint',
                            'wheel_rl_joint', 'wheel_rr_joint']
        self.wheel_angles = [0.0, 0.0, 0.0, 0.0]

        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.wheel_pub = self.create_publisher(Float64MultiArray, 'wheel_speeds', 10)

        if self.use_sim:
            self.odom_pub = self.create_publisher(Odometry, 'odom_ideal', 10)
            self.base_cmd_pub = self.create_publisher(Twist, 'base_cmd_vel', 10)
            self.wheel_cmd_pubs = [
                self.create_publisher(Float64, f'wheel_{n}_cmd', 10)
                for n in ('fl', 'fr', 'rl', 'rr')
            ]
        else:
            self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
            self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
            self.tf_broadcaster = TransformBroadcaster(self)

        self.create_timer(self.dt, self.update)
        self.get_logger().info(f'kinematics_node started (use_sim={self.use_sim})')

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.last_cmd_time = self.get_clock().now()

    def update(self):
        now = self.get_clock().now()
        age = (now - self.last_cmd_time).nanoseconds * 1e-9
        # safety: no recent command -> stop
        vx, vy, w = self.cmd if age < self.timeout else (0.0, 0.0, 0.0)

        # command -> wheel speeds (scaled to the motor limit)
        ws = self.kin.scale(self.kin.inverse(vx, vy, w), self.max_w)
        ws = [float(v) for v in ws]
        wheel_msg = Float64MultiArray()
        wheel_msg.data = ws
        self.wheel_pub.publish(wheel_msg)

        # wheel speeds -> actual robot motion (after scaling) -> integrate pose
        vxb, vyb, wb = self.kin.forward(ws)
        c, s = math.cos(self.th), math.sin(self.th)
        self.x += (vxb * c - vyb * s) * self.dt
        self.y += (vxb * s + vyb * c) * self.dt
        self.th += wb * self.dt

        stamp = now.to_msg()
        qz = math.sin(self.th / 2.0)
        qw = math.cos(self.th / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vxb
        odom.twist.twist.linear.y = vyb
        odom.twist.twist.angular.z = wb
        self.odom_pub.publish(odom)

        if self.use_sim:
            # achievable body velocity (after wheel-limit scaling) drives the base in Gazebo
            twist = Twist()
            twist.linear.x = float(vxb)
            twist.linear.y = float(vyb)
            twist.angular.z = float(wb)
            self.base_cmd_pub.publish(twist)
            # the same wheel speeds spin the wheels in Gazebo
            for pub, speed in zip(self.wheel_cmd_pubs, ws):
                pub.publish(Float64(data=speed))
            return

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf)

        # wheel angles = integral of wheel speeds
        for i in range(4):
            self.wheel_angles[i] += ws[i] * self.dt
        js = JointState()
        js.header.stamp = stamp
        js.name = self.wheel_names
        js.position = list(self.wheel_angles)
        js.velocity = list(ws)
        self.joint_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = KinematicsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
