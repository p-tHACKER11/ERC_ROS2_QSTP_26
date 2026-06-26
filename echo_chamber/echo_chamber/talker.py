#!/usr/bin/env pyhton3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import random


class Talker(Node):

    def __init__(self):
        super().__init__("talker")
        self.publisher = self.create_publisher(Float32, '/random_number',10)
        self.timer = self.create_timer(1.0, self.timer_callback)
    def timer_callback(self):
        msg = Float32()
        msg.data = random.uniform(0.0, 100.0)
        self.publisher.publish(msg)
        self.get_logger().info(f'publishing: {msg.data}')
        


def main(args=None):
    rclpy.init(args=args)
    node = Talker()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()