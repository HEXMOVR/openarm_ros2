#!/usr/bin/env python3

import argparse
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class DescriptionPublisher(Node):
    def __init__(self, robot_description: str, robot_description_semantic: str):
        super().__init__("openarm_description_publisher")
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.robot_pub = self.create_publisher(
            String, "robot_description", qos)
        self.semantic_pub = self.create_publisher(
            String, "robot_description_semantic", qos)

        self.robot_msg = String(data=robot_description)
        self.semantic_msg = String(data=robot_description_semantic)
        self.timer = self.create_timer(1.0, self.publish_once)
        self.publish_once()

    def publish_once(self):
        self.robot_pub.publish(self.robot_msg)
        self.semantic_pub.publish(self.semantic_msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot-description-file", required=True)
    parser.add_argument("--robot-description-semantic-file", required=True)
    args, _unknown = parser.parse_known_args()

    with open(args.robot_description_file, "r", encoding="utf-8") as handle:
        robot_description = handle.read()
    with open(args.robot_description_semantic_file, "r", encoding="utf-8") as handle:
        robot_description_semantic = handle.read()

    rclpy.init(args=None)
    node = DescriptionPublisher(robot_description, robot_description_semantic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
