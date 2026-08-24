#!/usr/bin/env python3
"""gripper_controller(ForwardCommandController, position)へ目標値を送る。
使い方: send_gripper.py 0.04   (openなら0.04, closeは0.015など)
"""
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


def main():
    value = float(sys.argv[1])
    rclpy.init()
    node = Node('gripper_sender')
    pub = node.create_publisher(Float64MultiArray, '/gripper_controller/commands', 10)
    time.sleep(1.0)  # publisherがdiscoveryされるまで待つ
    msg = Float64MultiArray()
    msg.data = [value]
    # WSL2上のFastRTPSが不安定なため複数回publishして確実に届かせる
    for _ in range(10):
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(0.2)
    print(f"sent gripper command {value}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
