#!/usr/bin/env python3
"""/gazebo/model_states (gazebo_msgs/ModelStates) を購読し、指定モデル名の
現在のxyz座標を表示する。ros2 CLIが不安定なためrclpyで直接購読する。
"""
import sys
import time

import rclpy
from rclpy.node import Node
from gazebo_msgs.msg import ModelStates


class ModelStateChecker(Node):
    def __init__(self, model_name):
        super().__init__('model_state_checker')
        self.model_name = model_name
        self.last = None
        self.count = 0
        self.create_subscription(ModelStates, '/gazebo/model_states', self.cb, 10)

    def cb(self, msg):
        self.count += 1
        if self.model_name in msg.name:
            idx = msg.name.index(self.model_name)
            self.last = msg.pose[idx]


def main():
    model_name = sys.argv[1] if len(sys.argv) > 1 else 'cube'
    duration = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
    rclpy.init()
    node = ModelStateChecker(model_name)
    start = time.time()
    while time.time() - start < duration:
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.last is None:
        print(f"NOT_FOUND model={model_name} msgs_received={node.count}")
    else:
        p = node.last.position
        print(f"model={model_name} msgs_received={node.count} x={p.x:.4f} y={p.y:.4f} z={p.z:.4f}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
