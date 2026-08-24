#!/usr/bin/env python3
"""arm_controller(FollowJointTrajectory)へ1点の目標関節角を送るヘルパー。

使い方: send_arm_goal.py j1 j2 j3 j4 j5 j6 j7 duration_sec
"""
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = [f'panda_joint{i}' for i in range(1, 8)]


class ArmGoalSender(Node):
    def __init__(self):
        super().__init__('arm_goal_sender')
        self.client = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')

    def send(self, positions, duration):
        self.client.wait_for_server(timeout_sec=10.0)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = positions
        pt.time_from_start.sec = int(duration)
        pt.time_from_start.nanosec = int((duration % 1) * 1e9)
        goal.trajectory.points = [pt]
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            print("GOAL_REJECTED")
            return False
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=duration + 10.0)
        result = result_future.result()
        if result is None:
            print("RESULT_TIMEOUT")
            return False
        print(f"RESULT error_code={result.result.error_code}")
        return True


def main():
    positions = [float(x) for x in sys.argv[1:8]]
    duration = float(sys.argv[8]) if len(sys.argv) > 8 else 3.0
    rclpy.init()
    node = ArmGoalSender()
    node.send(positions, duration)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
