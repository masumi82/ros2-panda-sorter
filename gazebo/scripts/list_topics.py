#!/usr/bin/env python3
import rclpy
from rclpy.node import Node


def main():
    rclpy.init()
    node = Node('topic_lister')
    import time
    time.sleep(1.0)
    for name, types in sorted(node.get_topic_names_and_types()):
        print(name, types)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
