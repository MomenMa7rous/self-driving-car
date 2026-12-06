import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray


class WheelSetpointSplitter(Node):
    def __init__(self):
        super().__init__('wheel_setpoint_splitter')
        self.left = self.create_publisher(Float64, 'sim/left_wheel_setpoint', 10)
        self.right = self.create_publisher(Float64, 'sim/right_wheel_setpoint', 10)
        self.create_subscription(Float64MultiArray, 'wheel_setpoint', self.cb, 10)

    def cb(self, msg):
        l, r = Float64(), Float64()
        l.data, r.data = float(msg.data[0]), float(msg.data[1])
        self.left.publish(l)
        self.right.publish(r)


def main():
    rclpy.init()
    node = WheelSetpointSplitter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()