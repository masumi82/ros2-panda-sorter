#!/usr/bin/env python3
"""指定フレームのworld相対姿勢をtf2から取得して表示する(FK確認用)。"""
import sys
import time

import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


def main():
    target_frame = sys.argv[1] if len(sys.argv) > 1 else 'panda_hand'
    source_frame = sys.argv[2] if len(sys.argv) > 2 else 'world'
    duration = float(sys.argv[3]) if len(sys.argv) > 3 else 3.0

    rclpy.init()
    node = Node('tf_lookup')
    buf = Buffer()
    listener = TransformListener(buf, node)

    start = time.time()
    result = None
    while time.time() - start < duration:
        rclpy.spin_once(node, timeout_sec=0.2)
        try:
            t = buf.lookup_transform(source_frame, target_frame, rclpy.time.Time())
            result = t
        except Exception:
            pass
    if result is None:
        print(f"TF_LOOKUP_FAILED {source_frame}->{target_frame}")
    else:
        tr = result.transform.translation
        print(f"{source_frame}->{target_frame} x={tr.x:.4f} y={tr.y:.4f} z={tr.z:.4f}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
