#!/usr/bin/env python3

import argparse
import sys
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


SAFE_INCREMENT_LIMITS = {
    1: 0.05,
    2: 0.05,
    3: 0.05,
    4: 0.10,
    5: 0.10,
    6: 0.10,
    7: 0.10,
}


class JointIncrementClient(Node):
    def __init__(self, arm_prefix: str, increments: dict[int, float], duration: float):
        super().__init__("openarm_send_joint_increment")
        self.arm_prefix = arm_prefix
        self.increments = increments
        self.duration = duration
        self.current_state = None

        self.subscription = self.create_subscription(
            JointState, "/joint_states", self.joint_state_callback, 10
        )
        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/joint_trajectory_controller/follow_joint_trajectory",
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

    def build_goal(self, joint_state: JointState) -> FollowJointTrajectory.Goal:
        desired_joint_names = [
            f"openarm_{self.arm_prefix}_joint{i}" for i in range(1, 8)
        ]

        name_to_position = {name: pos for name, pos in zip(
            joint_state.name, joint_state.position)}
        missing = [
            name for name in desired_joint_names if name not in name_to_position]
        if missing:
            raise RuntimeError(
                "Missing expected joints in /joint_states: " +
                ", ".join(missing)
            )

        positions = [name_to_position[name] for name in desired_joint_names]
        for joint_index, delta in self.increments.items():
            positions[joint_index - 1] += delta

        point = JointTrajectoryPoint()
        point.positions = positions
        sec = int(self.duration)
        nanosec = int((self.duration - sec) * 1e9)
        point.time_from_start.sec = sec
        point.time_from_start.nanosec = nanosec

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = desired_joint_names
        goal.trajectory.points = [point]
        return goal

    def send_goal_and_wait(self, goal: FollowJointTrajectory.Goal) -> int:
        if not self.action_client.wait_for_server(timeout_sec=3.0):
            raise RuntimeError("Trajectory action server is not available.")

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
        description=(
            "Read current /joint_states and send a small absolute trajectory increment. "
            "By default this keeps every other joint at its current position."
        )
    )
    parser.add_argument(
        "--arm",
        choices=["left", "right"],
        default="left",
        help="Arm side used for joint naming.",
    )
    parser.add_argument(
        "--joint",
        type=int,
        choices=range(1, 8),
        metavar="[1-7]",
        help="Single-joint mode: joint index to increment.",
    )
    parser.add_argument(
        "--delta",
        type=float,
        help="Single-joint mode: increment in radians applied on top of the current joint position.",
    )
    parser.add_argument(
        "--move",
        action="append",
        default=[],
        metavar="JOINT:DELTA",
        help=(
            "Multi-joint mode. Repeat this flag to apply multiple increments at once, "
            'for example "--move 1:0.05 --move 2:-0.03".'
        ),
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
        help="Print the computed absolute target positions but do not send a trajectory goal.",
    )
    parser.add_argument(
        "--force",
        action="store_true",
        help="Allow increments larger than the built-in per-joint safety limits.",
    )
    args = parser.parse_args()

    if args.move:
        if args.joint is not None or args.delta is not None:
            parser.error(
                "Use either --move ... or the legacy --joint/--delta pair, not both.")
    else:
        if args.joint is None or args.delta is None:
            parser.error(
                "Provide either --move JOINT:DELTA (repeatable) or both --joint and --delta.")

    return args


def parse_increments(args) -> dict[int, float]:
    increments: dict[int, float] = {}

    if args.move:
        for move in args.move:
            try:
                joint_str, delta_str = move.split(":", 1)
                joint_index = int(joint_str)
                delta = float(delta_str)
            except ValueError as exc:
                raise ValueError(
                    f"Invalid --move '{move}'. Expected format JOINT:DELTA, for example 3:0.05."
                ) from exc

            if joint_index < 1 or joint_index > 7:
                raise ValueError(
                    f"Joint index out of range in --move '{move}'. Expected 1..7.")

            increments[joint_index] = increments.get(joint_index, 0.0) + delta
    else:
        increments[args.joint] = args.delta

    return increments


def validate_increments(increments: dict[int, float], force: bool) -> None:
    violations = []
    for joint_index, delta in sorted(increments.items()):
        limit = SAFE_INCREMENT_LIMITS[joint_index]
        if abs(delta) > limit:
            violations.append((joint_index, delta, limit))

    if not violations or force:
        return

    details = ", ".join(
        f"joint{joint} delta={delta:.4f} exceeds limit={limit:.4f}"
        for joint, delta, limit in violations
    )
    raise ValueError(
        "Increment rejected by safety limits: "
        + details
        + ". Use --force to bypass."
    )


def main():
    args = parse_args()
    increments = parse_increments(args)
    validate_increments(increments, args.force)
    rclpy.init()
    node = JointIncrementClient(
        arm_prefix=args.arm,
        increments=increments,
        duration=args.duration,
    )

    try:
        joint_state = node.wait_for_joint_state()
        goal = node.build_goal(joint_state)
        targets = goal.trajectory.points[0].positions
        move_summary = ", ".join(
            f"joint={joint} delta={delta:.4f} target={targets[joint - 1]:.4f}"
            for joint, delta in sorted(increments.items())
        )
        if args.dry_run:
            print(
                f"Dry run: arm={args.arm} {move_summary} duration={args.duration:.2f}s"
            )
            return 0

        error_code = node.send_goal_and_wait(goal)
        if error_code != 0:
            raise RuntimeError(
                f"Trajectory execution failed with error_code={error_code}.")
        print(
            f"Sent increment: arm={args.arm} {move_summary} duration={args.duration:.2f}s")
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
