#!/usr/bin/env python3

import argparse
import json
import sys
from pathlib import Path

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint


class PoseSendClient(Node):
    def __init__(self):
        super().__init__("openarm_send_pose")
        self.arm_action_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/joint_trajectory_controller/follow_joint_trajectory",
        )
        self.gripper_action_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/gripper_controller/follow_joint_trajectory",
        )

    def build_arm_goal(self, pose: dict, duration: float) -> FollowJointTrajectory.Goal:
        joint_names = pose.get("joint_names")
        positions = pose.get("positions")
        if not isinstance(joint_names, list) or not isinstance(positions, list):
            raise RuntimeError(
                "Pose file must contain 'joint_names' and 'positions' lists.")
        if len(joint_names) != 7 or len(positions) != 7:
            raise RuntimeError(
                "Pose file must contain 7 joint names and 7 positions.")

        point = JointTrajectoryPoint()
        point.positions = [float(x) for x in positions]
        sec = int(duration)
        nanosec = int((duration - sec) * 1e9)
        point.time_from_start.sec = sec
        point.time_from_start.nanosec = nanosec

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joint_names
        goal.trajectory.points = [point]
        return goal

    def build_gripper_goal(self, pose: dict, duration: float):
        joint_name = pose.get("gripper_joint_name")
        position = pose.get("gripper_position")
        if joint_name is None or position is None:
            return None

        point = JointTrajectoryPoint()
        point.positions = [float(position)]
        sec = int(duration)
        nanosec = int((duration - sec) * 1e9)
        point.time_from_start.sec = sec
        point.time_from_start.nanosec = nanosec

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [joint_name]
        goal.trajectory.points = [point]
        return goal

    def send_goal_and_wait(self, action_client: ActionClient, goal: FollowJointTrajectory.Goal, server_name: str) -> int:
        if not action_client.wait_for_server(timeout_sec=3.0):
            raise RuntimeError(
                f"Timed out waiting for {server_name} action server.")

        future = action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError(f"{server_name} trajectory goal was rejected.")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result()
        if result is None:
            raise RuntimeError(f"No {server_name} trajectory result received.")
        return result.result.error_code


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Send an absolute pose JSON file to the trajectory controller. "
            "If the file contains gripper metadata the gripper controller is commanded too."
        )
    )
    parser.add_argument(
        "--file",
        required=True,
        help="Path to a pose JSON file created by openarm_capture_pose.py.",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=3.0,
        help="Trajectory duration in seconds.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print the loaded pose but do not send a trajectory goal.",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    pose_path = Path(args.file)
    try:
        pose = json.loads(pose_path.read_text())
    except Exception as exc:
        print(
            f"Error: failed to read pose file '{pose_path}': {exc}", file=sys.stderr)
        return 1

    if args.dry_run:
        print(json.dumps(pose, indent=2))
        return 0

    rclpy.init()
    node = PoseSendClient()
    try:
        arm_goal = node.build_arm_goal(pose, args.duration)
        gripper_goal = node.build_gripper_goal(pose, args.duration)

        arm_error_code = node.send_goal_and_wait(
            node.arm_action_client, arm_goal, "joint trajectory"
        )
        if arm_error_code != 0:
            raise RuntimeError(
                f"Arm trajectory execution failed with error_code={arm_error_code}."
            )

        if gripper_goal is not None:
            gripper_error_code = node.send_goal_and_wait(
                node.gripper_action_client, gripper_goal, "gripper trajectory"
            )
            if gripper_error_code != 0:
                raise RuntimeError(
                    f"Gripper execution failed with error_code={gripper_error_code}."
                )

        summary = f"Sent pose: file={pose_path} arm={pose.get('arm', 'unknown')} duration={args.duration:.2f}s"
        if gripper_goal is not None:
            summary += f" gripper={pose.get('gripper_position'):.4f}"
        print(summary)
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
