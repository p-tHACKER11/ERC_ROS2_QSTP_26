#!/usr/bin/env python3
import math
import os
import yaml
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from ament_index_python.packages import get_package_share_directory

from waypoint_follower.action import Mission


class MissionServer(Node):
    def __init__(self):
        super().__init__('mission_server')

        self._cb_group = ReentrantCallbackGroup()

        self._action_server = ActionServer(
            self,
            Mission,
            'follow_mission',
            execute_callback=self.execute_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self._cb_group,
        )

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10,
            callback_group=self._cb_group,
        )

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0

        # Tunable control gains
        self.linear_speed = 0.25
        self.angular_gain = 1.5
        self.distance_tolerance = 0.1
        self.control_rate_hz = 10

        self.get_logger().info('Mission server ready.')

    def odom_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Cancel request received.')
        return CancelResponse.ACCEPT

    def stop_robot(self):
        self.cmd_vel_pub.publish(Twist())

    def drive_to_point(self, goal_handle, target_x, target_y, index, status_prefix, total_distance_so_far):
        """
        Drives the robot toward (target_x, target_y) using a simple proportional
        controller. Publishes feedback each tick. Returns (cancelled: bool, distance_traveled: float).
        """
        distance_traveled = 0.0
        rate_period = 1.0 / self.control_rate_hz

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self.stop_robot()
                return True, distance_traveled

            dx = target_x - self.current_x
            dy = target_y - self.current_y
            distance = math.hypot(dx, dy)

            if distance <= self.distance_tolerance:
                self.stop_robot()
                break

            target_heading = math.atan2(dy, dx)
            heading_error = target_heading - self.current_yaw
            # normalize to [-pi, pi]
            heading_error = math.atan2(math.sin(heading_error), math.cos(heading_error))

            twist = Twist()
            if abs(heading_error) > 0.2:
                # Turn in place first if badly misaligned
                twist.linear.x = 0.0
                twist.angular.z = self.angular_gain * heading_error
            else:
                twist.linear.x = self.linear_speed
                twist.angular.z = self.angular_gain * heading_error

            prev_x, prev_y = self.current_x, self.current_y
            self.cmd_vel_pub.publish(twist)

            feedback = Mission.Feedback()
            feedback.current_waypoint_index = index
            feedback.status = f'{status_prefix} (dist remaining: {distance:.2f}m)'
            feedback.distance_to_target = float(distance)
            goal_handle.publish_feedback(feedback)

            time.sleep(rate_period)
            distance_traveled += math.hypot(self.current_x - prev_x, self.current_y - prev_y)

        return False, distance_traveled

    def execute_callback(self, goal_handle):
        mission_file = goal_handle.request.mission_file
        self.get_logger().info(f'Executing mission: {mission_file}')

        mission_path = os.path.join(
            get_package_share_directory('waypoint_follower'), 'missions', mission_file
        )

        try:
            with open(mission_path, 'r') as f:
                mission = yaml.safe_load(f)
        except Exception as e:
            self.get_logger().error(f'Failed to load mission file: {e}')
            goal_handle.abort()
            result = Mission.Result()
            result.success = False
            result.total_distance = 0.0
            result.waypoints_completed = 0
            return result

        base = mission['base']
        waypoints = mission['waypoints']
        return_to_base = mission.get('return_to_base', False)

        total_distance = 0.0
        waypoints_completed = 0

        for i, wp in enumerate(waypoints):
            status = f'en route to waypoint {i + 1}/{len(waypoints)}'
            cancelled, dist = self.drive_to_point(
                goal_handle, wp['x'], wp['y'], i, status, total_distance
            )
            total_distance += dist

            if cancelled:
                self.get_logger().info('Mission cancelled mid-flight.')
                goal_handle.canceled()
                result = Mission.Result()
                result.success = False
                result.total_distance = total_distance
                result.waypoints_completed = waypoints_completed
                return result

            waypoints_completed += 1

        if return_to_base:
            cancelled, dist = self.drive_to_point(
                goal_handle, base['x'], base['y'], len(waypoints), 'returning to base', total_distance
            )
            total_distance += dist

            if cancelled:
                self.get_logger().info('Mission cancelled while returning to base.')
                goal_handle.canceled()
                result = Mission.Result()
                result.success = False
                result.total_distance = total_distance
                result.waypoints_completed = waypoints_completed
                return result

        goal_handle.succeed()
        result = Mission.Result()
        result.success = True
        result.total_distance = total_distance
        result.waypoints_completed = waypoints_completed
        self.get_logger().info(
            f'Mission complete. Distance: {total_distance:.2f}m, waypoints: {waypoints_completed}'
        )
        return result


def main(args=None):
    rclpy.init(args=args)
    node = MissionServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
