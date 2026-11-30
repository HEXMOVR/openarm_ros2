#!/usr/bin/env python3

import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class PoseCaptureNode(Node):
    def __init__(self, arm_mode: str):
        super().__init__("openarm_capture_pose")
        self.arm_mode = arm_mode
        self.current_state = None
        self.subscription = self.create_subscription(
            JointState, "/joint_states", self.joint_state_callback, 10
        )

    def joint_state_callback(self, msg: JointState):
        self.current_state = msg

    def wait_for_joint_state(self, timeout_sec: float = 3.0) -> JointState:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.current_state is not None:
                return self.current_state
        raise RuntimeError("Timed out waiting for /joint_states.")

    def capture_pose(self, joint_state: JointState) -> dict:
        if self.arm_mode in ("left", "right"):
            arm_label = self.arm_mode
            arm_prefix = f"{self.arm_mode}_"
            arm_joint_names = [
                f"openarm_{arm_prefix}_joint{i}" for i in range(1, 8)]
            gripper_joint_name = f"openarm_{arm_prefix}_finger_joint1"
        else:
            arm_label = "v10"
            arm_joint_names = [f"openarm_joint{i}" for i in range(1, 8)]
            gripper_joint_name = "openarm_finger_joint1"

        name_to_position = {
            name: pos for name, pos in zip(joint_state.name, joint_state.position)
        }
        missing = [
            name for name in arm_joint_names if name not in name_to_position]
        if missing:
            raise RuntimeError(
                "Missing expected joints in /joint_states: " +
                ", ".join(missing)
            )

        pose = {
            "arm": arm_label,
            "joint_names": arm_joint_names,
            "positions": [name_to_position[name] for name in arm_joint_names],
        }

        if gripper_joint_name in name_to_position:
            pose["gripper_joint_name"] = gripper_joint_name
            pose["gripper_position"] = name_to_position[gripper_joint_name]

        return pose


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Capture the current arm pose from /joint_states and print it as JSON. "
            "Supports left/right prefixed arms and v10 single-arm naming. "
            "If the finger joint is present it is included as gripper metadata."
        )
    )
    parser.add_argument(
        "--arm",
        choices=["left", "right", "v10", "single"],
        default="left",
        help="Joint naming mode: left/right prefixed arms or v10/single unprefixed arm.",
    )
    parser.add_argument(
        "--pretty",
        action="store_true",
        help="Pretty-print the pose JSON.",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    arm_mode = "v10" if args.arm == "single" else args.arm
    node = PoseCaptureNode(arm_mode)

    try:
        joint_state = node.wait_for_joint_state()
        pose = node.capture_pose(joint_state)
        if args.pretty:
            print(json.dumps(pose, indent=2))
        else:
            print(json.dumps(pose, separators=(",", ":")))
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
