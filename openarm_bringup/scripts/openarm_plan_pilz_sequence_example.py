#!/usr/bin/env python3

import argparse
import sys
from copy import deepcopy

import rclpy
from moveit_msgs.msg import Constraints, JointConstraint, MotionSequenceItem
from moveit_msgs.srv import GetMotionSequence
from rclpy.node import Node
from sensor_msgs.msg import JointState


RIGHT_ARM_JOINTS = [
    "openarm_right_joint1",
    "openarm_right_joint2",
    "openarm_right_joint3",
    "openarm_right_joint4",
    "openarm_right_joint5",
    "openarm_right_joint6",
    "openarm_right_joint7",
]


def make_joint_goal(joint_names, positions):
    constraints = Constraints()
    for name, position in zip(joint_names, positions):
        constraint = JointConstraint()
        constraint.joint_name = name
        constraint.position = float(position)
        constraint.tolerance_above = 0.01
        constraint.tolerance_below = 0.01
        constraint.weight = 1.0
        constraints.joint_constraints.append(constraint)
    return constraints


class PilzSequenceExample(Node):
    def __init__(self, args):
        super().__init__("openarm_plan_pilz_sequence_example")
        self.args = args
        self.current_joint_state = None
        self.create_subscription(
            JointState, "/joint_states", self._joint_state_cb, 10)
        self.client = self.create_client(GetMotionSequence, args.service)

    def _joint_state_cb(self, msg):
        if all(name in msg.name for name in RIGHT_ARM_JOINTS):
            self.current_joint_state = msg

    def wait_for_joint_state(self):
        deadline = self.get_clock().now().nanoseconds + int(self.args.timeout * 1e9)
        while rclpy.ok() and self.current_joint_state is None:
            if self.get_clock().now().nanoseconds > deadline:
                raise RuntimeError(
                    "Timed out waiting for /joint_states with right-arm joints.")
            rclpy.spin_once(self, timeout_sec=0.1)

    def wait_for_service(self):
        if not self.client.wait_for_service(timeout_sec=self.args.timeout):
            raise RuntimeError(f"Timed out waiting for {self.args.service}.")

    def current_positions(self):
        by_name = dict(zip(self.current_joint_state.name,
                       self.current_joint_state.position))
        return [by_name[name] for name in RIGHT_ARM_JOINTS]

    def make_start_state(self, right_arm_positions):
        start_state = deepcopy(self.current_joint_state)
        by_name = dict(zip(start_state.name, start_state.position))
        for name, position in zip(RIGHT_ARM_JOINTS, right_arm_positions):
            by_name[name] = position
        start_state.position = [by_name[name] for name in start_state.name]
        start_state.velocity = [0.0] * len(start_state.name)
        start_state.effort = [0.0] * len(start_state.name)
        return start_state

    def make_item(self, target, blend_radius, start=None):
        item = MotionSequenceItem()
        item.blend_radius = blend_radius
        item.req.pipeline_id = "pilz_industrial_motion_planner"
        item.req.planner_id = "PTP"
        item.req.group_name = "right_arm"
        item.req.num_planning_attempts = 1
        item.req.allowed_planning_time = 5.0
        item.req.max_velocity_scaling_factor = 0.1
        item.req.max_acceleration_scaling_factor = 0.1
        if start is not None:
            item.req.start_state.joint_state = self.make_start_state(start)
        item.req.goal_constraints.append(
            make_joint_goal(RIGHT_ARM_JOINTS, target))
        return item

    def call(self):
        self.wait_for_service()
        self.wait_for_joint_state()

        start = self.current_positions()
        pose_a = deepcopy(start)
        pose_b = deepcopy(start)
        pose_c = deepcopy(start)

        pose_a[1] += 0.12
        pose_a[3] += 0.10
        pose_a[5] += 0.06
        pose_b[1] -= 0.10
        pose_b[3] += 0.18
        pose_b[5] -= 0.06
        pose_c[1] += 0.06
        pose_c[3] += 0.06
        pose_c[5] += 0.02

        request = GetMotionSequence.Request()
        request.request.items.append(
            self.make_item(pose_a, self.args.blend_radius, start=start)
        )
        request.request.items.append(
            self.make_item(pose_b, self.args.blend_radius))
        request.request.items.append(self.make_item(pose_c, 0.0))

        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        result = future.result()
        if result is None:
            raise RuntimeError("GetMotionSequence call failed.")

        response = result.response
        self.get_logger().info(f"MoveIt error code: {response.error_code.val}")
        self.get_logger().info(
            f"Planned sequence trajectories: {len(response.planned_trajectories)}"
        )
        for i, trajectory in enumerate(response.planned_trajectories):
            points = len(trajectory.joint_trajectory.points)
            self.get_logger().info(
                f"  segment {i}: {points} joint trajectory points")

        return 0 if response.error_code.val == 1 else 1


def main():
    parser = argparse.ArgumentParser(
        description="Plan a small Pilz PTP MotionSequence for right_arm without execution."
    )
    parser.add_argument("--service", default="/plan_sequence_path")
    parser.add_argument("--blend-radius", type=float, default=0.001)
    parser.add_argument("--timeout", type=float, default=10.0)
    args = parser.parse_args()

    rclpy.init()
    node = PilzSequenceExample(args)
    try:
        return node.call()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
