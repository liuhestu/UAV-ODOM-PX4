#!/usr/bin/env python3
"""Software-only synthetic odometry source. Never marked calibrated/real."""
import math
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from uav_core.runtime import QOS_ODOM_STREAM, assign, now_msg, wall_loop


def main(args=None):
    rclpy.init(args=args)
    node = Node("mock_state_source")
    try:
        mode = str(node.declare_parameter("mode", "static").value)
        rate_hz = float(node.declare_parameter("rate_hz", 30.0).value)
        pub = node.create_publisher(Odometry, "/mock/odom", QOS_ODOM_STREAM)
        start = time.monotonic()

        def tick():
            t = time.monotonic() - start
            msg = Odometry()
            msg.header.stamp = now_msg(node)
            msg.header.frame_id = "mock_world"
            msg.child_frame_id = "mock_body"
            if mode == "jump" and t > 2.0:
                assign(msg.pose.pose.position, [5.0, 0.0, 0.0])
            elif mode == "circle":
                assign(msg.pose.pose.position, [0.2 * math.cos(t), 0.2 * math.sin(t), 0.0])
            assign(msg.pose.pose.orientation, [0.0, 0.0, 0.0, 1.0])
            cov = [0.0] * 36
            for i in (0, 7, 14, 21, 28, 35):
                cov[i] = 0.001
            msg.pose.covariance = cov
            msg.twist.covariance = cov
            pub.publish(msg)

        wall_loop(node, rate_hz, tick)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
