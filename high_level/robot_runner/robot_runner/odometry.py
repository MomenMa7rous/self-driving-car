#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

WHEEL_DIAMETER = 0.07
WHEEL_BASE = 0.185088

LEFT_JOINT = 'left_wheel_joint'
RIGHT_JOINT = 'right_wheel_joint'

MAX_WHEEL_RAD_S = 30.0


class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry_node')

        self.declare_parameter('wheel_diameter', WHEEL_DIAMETER)
        self.declare_parameter('wheel_base', WHEEL_BASE)
        self.wheel_radius = self.get_parameter('wheel_diameter').value / 2.0
        self.wheel_base = self.get_parameter('wheel_base').value

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.sub = self.create_subscription(
            JointState, '/joint_states', self.on_joint_states, 10)

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.prev_l = None
        self.prev_r = None
        self.prev_time = None

        self.get_logger().info(
            f'Odometry node started (radius={self.wheel_radius:.4f}, '
            f'base={self.wheel_base:.4f})')

    def on_joint_states(self, msg):
        try:
            i_l = msg.name.index(LEFT_JOINT)
            i_r = msg.name.index(RIGHT_JOINT)
        except ValueError:
            self.get_logger().warn(
                f'joint names not found: {list(msg.name)}',
                throttle_duration_sec=2.0)
            return
        if max(i_l, i_r) >= len(msg.position):
            self.get_logger().warn(
                'joint_states has fewer positions than names',
                throttle_duration_sec=2.0)
            return
        pos_l = msg.position[i_l]
        pos_r = msg.position[i_r]

        msg_time = Time.from_msg(msg.header.stamp)
        if msg_time.nanoseconds == 0:
            msg_time = self.get_clock().now()
        stamp = msg_time.to_msg()

        if self.prev_l is None:
            self.prev_l, self.prev_r = pos_l, pos_r
            self.prev_time = msg_time
            return

        dt = (msg_time - self.prev_time).nanoseconds / 1e9
        self.prev_time = msg_time
        if dt <= 0:
            return

        d_rad_l = pos_l - self.prev_l
        d_rad_r = pos_r - self.prev_r
        self.prev_l, self.prev_r = pos_l, pos_r

        if abs(d_rad_l) / dt > MAX_WHEEL_RAD_S or abs(d_rad_r) / dt > MAX_WHEEL_RAD_S:
            self.get_logger().warn(
                'wheel jump rejected (speed above MAX_WHEEL_RAD_S)',
                throttle_duration_sec=2.0)
            return

        d_left = d_rad_l * self.wheel_radius
        d_right = d_rad_r * self.wheel_radius

        ds = (d_left + d_right) / 2.0
        dtheta = (d_right - d_left) / self.wheel_base

        theta_mid = self.theta + dtheta / 2.0
        self.x += ds * math.cos(theta_mid)
        self.y += ds * math.sin(theta_mid)
        self.theta += dtheta

        v = ds / dt
        w = dtheta / dt

        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_link'
        out.pose.pose.position.x = self.x
        out.pose.pose.position.y = self.y
        out.pose.pose.position.z = 0.0
        out.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        out.pose.pose.orientation.w = math.cos(self.theta / 2.0)
        out.twist.twist.linear.x = v
        out.twist.twist.angular.z = w
        self.odom_pub.publish(out)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation = out.pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = OdometryNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()