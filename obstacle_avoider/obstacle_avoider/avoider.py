#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool


class Avoider(Node):
    def __init__(self):
        super().__init__('avoider')

        # --- State variables ---
        self.is_active = False       # ON/OFF switch, controlled by /toggle_robot
        self.avoiding = False        # hysteresis flag: are we currently dodging?
        self.spiral_param = 1.0      # current angular.z for the spiral (shrinks over time)

        # Holds the most recently computed command; published on a fixed timer
        # so /cmd_vel keeps getting fresh messages regardless of /scan's rate
        # (Gazebo's diff-drive plugin can zero velocities if commands go stale).
        self.current_twist = Twist()

        # --- Publisher ---
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # --- Subscriber ---
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )

        # --- Service Server ---
        self.toggle_srv = self.create_service(
            SetBool, '/toggle_robot', self.toggle_callback
        )

        # --- Publish timer: fires independently of /scan, keeps cmd_vel fresh ---
        self.publish_timer = self.create_timer(0.05, self.publish_twist)  # 20 Hz

        self.get_logger().info('Avoider node started, robot is OFF')

    def publish_twist(self):
        self.cmd_pub.publish(self.current_twist)

    def toggle_callback(self, request, response):
        self.is_active = request.data
        self.avoiding = False
        if not self.is_active:
            self.current_twist = Twist()  # zero out immediately on turning off
        response.success = True
        response.message = f'Robot is now {"ON" if self.is_active else "OFF"}'
        return response

    def scan_callback(self, msg):
        twist = Twist()

        # OFF -> keep command at zero, nothing else to compute
        if not self.is_active:
            self.current_twist = twist
            return

        # --- Front sector detection ---
        front_index = round((0.0 - msg.angle_min) / msg.angle_increment)
        sector_width = 45  # wide cone, ~90 deg total, to catch angled obstacles
        start = max(0, front_index - sector_width)
        end = min(len(msg.ranges), front_index + sector_width + 1)
        front_sector = msg.ranges[start:end]

        # +inf = genuinely clear (keep). -inf/nan = sensor artifact (drop).
        values = [r for r in front_sector if r == r and r != float('-inf')]
        min_front = min(values) if values else float('inf')

        # --- Side readings, sanitized the same way ---
        left = msg.ranges[90]
        right = msg.ranges[270]
        if left != left or left == float('-inf'):
            left = float('inf')
        if right != right or right == float('-inf'):
            right = float('inf')

        ENTER_THRESHOLD = 1.8      # start avoiding this far out -- more reaction time
        EXIT_THRESHOLD = 1.2       # only resume spiral once clearly clear (hysteresis gap)
        SIDE_CLIP_THRESHOLD = 0.4  # something is right at our flank -- about to clip it

        # --- Side-clip safety check (front sector alone can't see this) ---
        if left < SIDE_CLIP_THRESHOLD or right < SIDE_CLIP_THRESHOLD:
            self.avoiding = True
            twist.linear.x = 0.0
            twist.angular.z = 0.6 if left > right else -0.6
            self.current_twist = twist
            return

        # --- Normal front-based hysteresis logic ---
        if self.avoiding:
            if min_front > EXIT_THRESHOLD:
                self.avoiding = False
            else:
                twist.linear.x = 0.0
                twist.angular.z = 0.6 if left > right else -0.6
        else:
            if min_front < ENTER_THRESHOLD:
                self.avoiding = True
                twist.linear.x = 0.0
                twist.angular.z = 0.6 if left > right else -0.6
            else:
                LINEAR_SPEED = 0.2
                twist.linear.x = LINEAR_SPEED
                twist.angular.z = self.spiral_param
                self.spiral_param = max(0.15, self.spiral_param - 0.005)

        self.current_twist = twist


def main(args=None):
    rclpy.init(args=args)
    node = Avoider()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()