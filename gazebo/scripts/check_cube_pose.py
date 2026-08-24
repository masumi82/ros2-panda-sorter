#!/usr/bin/env python3
"""キューブのpose(/cube/pose, nav_msgs/Odometry)を指定秒数購読し、
最後に受信したz座標を表示する簡易確認スクリプト。

ros2 CLI(ros2 topic echo等)がこのマシンで不安定なため、
rclpyで直接購読して数値を得る(タスク指示に従う)。
"""
import sys
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class CubePoseChecker(Node):
    def __init__(self, duration):
        super().__init__('cube_pose_checker')
        self.last_msg = None
        self.count = 0
        self.duration = duration
        self.create_subscription(Odometry, '/cube/pose', self.cb, 10)

    def cb(self, msg):
        self.last_msg = msg
        self.count += 1


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 3.0
    rclpy.init()
    node = CubePoseChecker(duration)
    start = time.time()
    while time.time() - start < duration:
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.last_msg is None:
        print("NO_MESSAGE_RECEIVED count=0")
    else:
        p = node.last_msg.pose.pose.position
        print(f"count={node.count} x={p.x:.4f} y={p.y:.4f} z={p.z:.4f}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
