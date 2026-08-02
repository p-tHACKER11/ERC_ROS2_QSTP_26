#!/usr/bin/env python3
import sys

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from waypoint_follower.action import Mission


class MissionClient(Node):
    def __init__(self, mission_file):
        super().__init__('mission_client')
        self._action_client = ActionClient(self, Mission, 'follow_mission')
        self.mission_file = mission_file
        self._goal_handle = None
        self._done = False

    def send_goal(self):
        self.get_logger().info('Waiting for mission_server action server...')
        self._action_client.wait_for_server()

        goal_msg = Mission.Goal()
        goal_msg.mission_file = self.mission_file

        self.get_logger().info(f'Sending mission goal: {self.mission_file}')
        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback
        )
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected by server.')
            self._done = True
            return

        self.get_logger().info('Goal accepted by server.')
        self._goal_handle = goal_handle

        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback_msg):
        fb = feedback_msg.feedback
        self.get_logger().info(
            f'[waypoint {fb.current_waypoint_index}] {fb.status} '
            f'(distance_to_target: {fb.distance_to_target:.2f}m)'
        )

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(
            f'Result -> success: {result.success}, '
            f'total_distance: {result.total_distance:.2f}m, '
            f'waypoints_completed: {result.waypoints_completed}'
        )
        self._done = True

    def cancel_goal(self):
        if self._goal_handle is not None:
            self.get_logger().info('Sending cancel request...')
            cancel_future = self._goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(self.cancel_done_callback)

    def cancel_done_callback(self, future):
        cancel_response = future.result()
        if len(cancel_response.goals_canceling) > 0:
            self.get_logger().info('Cancel request accepted by server.')
        else:
            self.get_logger().info('Cancel request rejected or goal already finished.')

    def is_done(self):
        return self._done


def main(args=None):
    rclpy.init(args=args)

    mission_file = sys.argv[1] if len(sys.argv) > 1 else 'mission_square.yaml'

    node = MissionClient(mission_file)
    node.send_goal()

    try:
        while rclpy.ok() and not node.is_done():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().info('KeyboardInterrupt received, cancelling mission...')
        node.cancel_goal()
        # Keep spinning briefly so the cancel request and its response actually
        # get processed before we shut down.
        end_time = node.get_clock().now().nanoseconds + int(3e9)
        while rclpy.ok() and node.get_clock().now().nanoseconds < end_time:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
