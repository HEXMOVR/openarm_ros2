#!/usr/bin/env python3

import argparse
import sys

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint


GRIPPER_PRESETS = {
    # v2 pinch-gripper joint conventions: left is positive, right is
    # negative; zero is the closed reference position.
    "left": {"open": 0.785398, "mid": 0.392699, "close": 0.0},
    "right": {"open": -0.785398, "mid": -0.392699, "close": 0.0},
    # Preserve the validated v1 single-arm presets.
    "v10": {"open": 1.0, "mid": 1.7, "close": 2.3},
}


class GripperClient(Node):
    def __init__(self, arm: str):
        super().__init__("openarm_send_gripper")
        self.arm = arm
        if arm == "v10":
            self.joint_name = "openarm_finger_joint1"
        else:
            self.joint_name = f"openarm_{arm}_finger_joint1"
        action_name = (
            "/gripper_controller/follow_joint_trajectory"
            if arm == "v10"
            else f"/{arm}_gripper_controller/follow_joint_trajectory"
        )
        self.action_client = ActionClient(
            self, FollowJointTrajectory, action_name)

    def build_goal(self, position: float, duration: float) -> FollowJointTrajectory.Goal:
        point = JointTrajectoryPoint()
        point.positions = [position]
        sec = int(duration)
        nanosec = int((duration - sec) * 1e9)
        point.time_from_start.sec = sec
        point.time_from_start.nanosec = nanosec

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [self.joint_name]
        goal.trajectory.points = [point]
        return goal

    def send_goal_and_wait(self, goal: FollowJointTrajectory.Goal) -> int:
        if not self.action_client.wait_for_server(timeout_sec=3.0):
            raise RuntimeError(
                "Timed out waiting for gripper trajectory action server.")

        future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("Gripper goal was rejected.")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result()
        if result is None:
            raise RuntimeError("No gripper result received.")
        return result.result.error_code


def parse_args():
    parser = argparse.ArgumentParser(
        description="Send a preset or explicit target position to the gripper controller."
    )
    parser.add_argument(
        "--arm",
        choices=["left", "right", "v10"],
        default="left",
        help="Arm naming mode. Use 'v10' for the single-arm v10 chain.",
    )
    parser.add_argument(
        "--preset",
        choices=("open", "mid", "close"),
        help="Named gripper target based on the selected arm's working range.",
    )
    parser.add_argument(
        "--position",
        type=float,
        help="Explicit gripper target position. Use this instead of --preset for manual tuning.",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=2.0,
        help="Trajectory duration in seconds.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print the resolved gripper command but do not send it.",
    )
    args = parser.parse_args()

    if (args.preset is None) == (args.position is None):
        parser.error("Provide exactly one of --preset or --position.")

    return args


def main():
    args = parse_args()
    position = (
        args.position
        if args.position is not None
        else GRIPPER_PRESETS[args.arm][args.preset]
    )

    if args.dry_run:
        source = f"preset={args.preset}" if args.preset is not None else "manual"
        print(
            f"Dry run: arm={args.arm} {source} position={position:.4f} duration={args.duration:.2f}s"
        )
        return 0

    rclpy.init()
    node = GripperClient(args.arm)
    try:
        goal = node.build_goal(position, args.duration)
        error_code = node.send_goal_and_wait(goal)
        if error_code != 0:
            raise RuntimeError(
                f"Gripper execution failed with error_code={error_code}.")
        source = f"preset={args.preset}" if args.preset is not None else "manual"
        print(
            f"Sent gripper target: arm={args.arm} {source} position={position:.4f} duration={args.duration:.2f}s"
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
