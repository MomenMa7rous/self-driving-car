#!/usr/bin/env python3
"""Fuse three ultrasonic sensor_msgs/Range topics into one fake LaserScan."""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range


class UltrasonicToScan(Node):
    def __init__(self):
        super().__init__('ultrasonic_to_scan')

        self.declare_parameter('scan_frame_id', 'base_link')
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('angle_increment_deg', 1.0)
        self.declare_parameter('timeout', 0.5)
        self.declare_parameter('front_pose', [0.10, 0.0, 0.0])
        self.declare_parameter('left_pose', [0.0, 0.10, math.pi / 2])
        self.declare_parameter('right_pose', [0.0, -0.10, -math.pi / 2])

        self.frame_id = self.get_parameter('scan_frame_id').value
        self.inc = math.radians(self.get_parameter('angle_increment_deg').value)
        self.timeout = self.get_parameter('timeout').value
        rate = self.get_parameter('publish_rate').value

        # Full 360 degree scan, -pi .. pi
        self.angle_min = -math.pi
        self.angle_max = math.pi - self.inc
        self.n = int(round((self.angle_max - self.angle_min) / self.inc)) + 1

        # name -> (x, y, yaw)
        self.poses = {
            'front': self.get_parameter('front_pose').value,
            'left': self.get_parameter('left_pose').value,
            'right': self.get_parameter('right_pose').value,
        }
        self.latest = {}  # name -> (Range msg, receive time)

        for name in self.poses:
            self.create_subscription(
                Range, f'us/{name}',
                lambda msg, n=name: self.range_cb(n, msg),
                qos_profile_sensor_data)

        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.create_timer(1.0 / rate, self.publish_scan)
        self.get_logger().info('Listening on us/front, us/left, us/right -> /scan')

    def range_cb(self, name, msg):
        self.latest[name] = (msg, self.get_clock().now())

    def publish_scan(self):
        now = self.get_clock().now()
        ranges = [math.inf] * self.n
        range_min = math.inf
        range_max = 0.0

        for name, (x, y, yaw) in self.poses.items():
            if name not in self.latest:
                continue
            msg, rx = self.latest[name]
            if (now - rx).nanoseconds * 1e-9 > self.timeout:
                continue

            range_min = min(range_min, msg.min_range)
            range_max = max(range_max, msg.max_range)

            r = msg.range
            if not math.isfinite(r) or r < msg.min_range or r > msg.max_range:
                continue  # nothing detected / invalid

            # Spread the single reading across the sensor's field-of-view cone
            half = msg.field_of_view / 2.0
            steps = int(half / self.inc)
            for k in range(-steps, steps + 1):
                a = yaw + k * self.inc
                px = x + r * math.cos(a)
                py = y + r * math.sin(a)
                theta = math.atan2(py, px)
                rho = math.hypot(px, py)
                idx = int(round((theta - self.angle_min) / self.inc))
                if 0 <= idx < self.n and rho < ranges[idx]:
                    ranges[idx] = rho

        scan = LaserScan()
        scan.header.stamp = now.to_msg()
        scan.header.frame_id = self.frame_id
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.inc
        scan.time_increment = 0.0
        scan.scan_time = 1.0 / self.get_parameter('publish_rate').value
        scan.range_min = range_min if math.isfinite(range_min) else 0.02
        scan.range_max = range_max if range_max > 0.0 else 4.0
        scan.ranges = ranges
        self.pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = UltrasonicToScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
