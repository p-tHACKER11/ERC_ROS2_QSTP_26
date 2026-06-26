#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class Listener(Node):

    def __init__(self):
        super().__init__("listener")
        self.subscriber = self.create_subscription(Float32, '/random_number', self.listener_callback, 10)

    def listener_callback(self, msg):
        received =msg.data
        multiplier = 2.0
        multiplied = received * multiplier
        self.get_logger().info(f'Received: {received}, Multiplied value: {multiplied}')

def main(args=None):
    rclpy.init(args=args)
    node = Listener()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()