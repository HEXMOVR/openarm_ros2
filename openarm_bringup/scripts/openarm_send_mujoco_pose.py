#!/usr/bin/env python3

import argparse
import json
import math
import sys
from pathlib import Path

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint


JOINT_NAMES_V10 = [f"openarm_joint{i}" for i in range(1, 8)]


def wrap_to_pi(value: float) -> float:
    return math.atan2(math.sin(value), math.cos(value))


def extract_positions(payload):
    if isinstance(payload, dict):
        if "positions" in payload:
            return payload["positions"]
        if "qpos" in payload:
            return payload["qpos"]
        if "joint_positions" in payload:
            return payload["joint_positions"]
    if isinstance(payload, list):
        return payload
    raise RuntimeError(
        "Input must be a list of 7 positions or a dict with 'positions'/'qpos'.")


class MujocoPoseClient(Node):
    def __init__(self):
        super().__init__("openarm_send_mujoco_pose")
        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/joint_trajectory_controller/follow_joint_trajectory",
        )

    def build_goal(self, positions, duration: float, wrap: bool) -> FollowJointTrajectory.Goal:
        if len(positions) != 7:
            raise RuntimeError(
                f"Expected 7 joint positions, got {len(positions)}.")

        point = JointTrajectoryPoint()
        if wrap:
            point.positions = [wrap_to_pi(float(x)) for x in positions]
        else:
            point.positions = [float(x) for x in positions]
        sec = int(duration)
        nanosec = int((duration - sec) * 1e9)
        point.time_from_start.sec = sec
        point.time_from_start.nanosec = nanosec

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINT_NAMES_V10
        goal.trajectory.points = [point]
        return goal

    def send_goal_and_wait(self, goal: FollowJointTrajectory.Goal) -> int:
        if not self.action_client.wait_for_server(timeout_sec=3.0):
            raise RuntimeError(
                "Timed out waiting for joint trajectory action server.")

        future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("Trajectory goal was rejected.")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result()
        if result is None:
            raise RuntimeError("No trajectory result received.")
        return result.result.error_code


def parse_args():
    parser = argparse.ArgumentParser(
        description="Send a MuJoCo-style 7-axis arm pose to the v10 joint trajectory controller."
    )
    parser.add_argument(
        "--file",
        help="JSON file containing a 7-element list or a dict with 'positions' / 'qpos'.",
    )
    parser.add_argument(
        "--positions",
        nargs=7,
        type=float,
        help="Seven joint positions in MuJoCo/ROS joint order.",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=3.0,
        help="Trajectory duration in seconds.",
    )
    parser.add_argument(
        "--no-wrap",
        action="store_true",
        help="Do not wrap angles to [-pi, pi] before sending.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print the resolved command but do not send it.",
    )
    args = parser.parse_args()

    if (args.file is None) == (args.positions is None):
        parser.error("Provide exactly one of --file or --positions.")

    return args


def load_positions(args):
    if args.positions is not None:
        return list(args.positions)

    pose_path = Path(args.file)
    try:
        payload = json.loads(pose_path.read_text())
    except Exception as exc:
        raise RuntimeError(
            f"Failed to read JSON '{pose_path}': {exc}") from exc
    positions = extract_positions(payload)
    if len(positions) != 7:
        raise RuntimeError(
            f"File '{pose_path}' does not contain exactly 7 positions.")
    return positions


def main():
    args = parse_args()
    try:
        positions = load_positions(args)
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    resolved = [wrap_to_pi(x) for x in positions] if not args.no_wrap else [
        float(x) for x in positions]

    if args.dry_run:
        print(
            json.dumps(
                {
                    "joint_names": JOINT_NAMES_V10,
                    "positions": resolved,
                    "duration": args.duration,
                },
                indent=2,
            )
        )
        return 0

    rclpy.init()
    node = MujocoPoseClient()
    try:
        goal = node.build_goal(positions, args.duration, wrap=not args.no_wrap)
        error_code = node.send_goal_and_wait(goal)
        if error_code != 0:
            raise RuntimeError(
                f"Trajectory execution failed with error_code={error_code}.")
        print(
            f"Sent MuJoCo pose: duration={args.duration:.2f}s positions="
            + " ".join(f"{x:.6f}" for x in resolved)
        )
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
