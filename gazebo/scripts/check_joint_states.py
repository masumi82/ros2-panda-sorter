#!/usr/bin/env python3
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class Checker(Node):
    def __init__(self):
        super().__init__('joint_state_checker')
        self.last = None
        self.create_subscription(JointState, '/joint_states', self.cb, 10)

    def cb(self, msg):
        self.last = msg


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
    rclpy.init()
    node = Checker()
    start = time.time()
    while time.time() - start < duration:
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.last is None:
        print("NO_JOINT_STATES")
    else:
        for n, p in zip(node.last.name, node.last.position):
            print(f"{n}: {p:.4f}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
