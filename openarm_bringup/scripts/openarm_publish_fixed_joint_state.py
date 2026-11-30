#!/usr/bin/env python3

import argparse
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class FixedJointStatePublisher(Node):
    def __init__(self, joint_names: list[str], positions: list[float], rate_hz: float):
        super().__init__("openarm_fixed_joint_state_publisher")
        self.publisher = self.create_publisher(JointState, "joint_states", 10)
        self.joint_names = joint_names
        self.positions = positions
        self.timer = self.create_timer(1.0 / rate_hz, self.publish_state)

    def publish_state(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = self.positions
        self.publisher.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--joint-name", action="append", required=True)
    parser.add_argument("--position", action="append", type=float)
    parser.add_argument("--rate", type=float, default=10.0)
    args, _unknown = parser.parse_known_args()

    positions = args.position or [0.0]
    if len(positions) == 1:
        positions *= len(args.joint_name)
    if len(positions) != len(args.joint_name):
        parser.error(
            "--position must be specified once or once for each --joint-name")

    rclpy.init(args=None)
    node = FixedJointStatePublisher(args.joint_name, positions, args.rate)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
