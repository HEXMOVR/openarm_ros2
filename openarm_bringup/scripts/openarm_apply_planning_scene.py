#!/usr/bin/env python3

import argparse
import math
import os
import struct
import sys
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, Pose
import rclpy
import yaml
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive


def quaternion_from_rpy(roll: float, pitch: float, yaw: float):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def make_pose(config: dict) -> Pose:
    pose_config = config.get("pose", {})
    position = pose_config.get("position", [0.0, 0.0, 0.0])
    orientation_rpy = pose_config.get("orientation_rpy", [0.0, 0.0, 0.0])

    pose = Pose()
    pose.position.x = float(position[0])
    pose.position.y = float(position[1])
    pose.position.z = float(position[2])
    qx, qy, qz, qw = quaternion_from_rpy(
        float(orientation_rpy[0]), float(
            orientation_rpy[1]), float(orientation_rpy[2])
    )
    pose.orientation.x = qx
    pose.orientation.y = qy
    pose.orientation.z = qz
    pose.orientation.w = qw
    return pose


def make_primitive(config: dict) -> SolidPrimitive:
    primitive = SolidPrimitive()
    object_type = str(config["type"]).lower()
    dimensions = [float(value) for value in config["dimensions"]]
    if object_type == "box":
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = dimensions
    elif object_type == "cylinder":
        primitive.type = SolidPrimitive.CYLINDER
        primitive.dimensions = dimensions
    elif object_type == "sphere":
        primitive.type = SolidPrimitive.SPHERE
        primitive.dimensions = dimensions
    else:
        raise ValueError(f"Unsupported collision object type: {object_type}")
    return primitive


def resolve_mesh_path(path: str) -> str:
    if path.startswith("package://"):
        package_and_path = path[len("package://"):]
        package_name, relative_path = package_and_path.split("/", 1)
        return os.path.join(get_package_share_directory(package_name), relative_path)
    return path


def make_point(values, scale) -> Point:
    point = Point()
    point.x = float(values[0]) * scale[0]
    point.y = float(values[1]) * scale[1]
    point.z = float(values[2]) * scale[2]
    return point


def load_binary_stl(data: bytes, scale) -> Mesh | None:
    if len(data) < 84:
        return None
    triangle_count = struct.unpack_from("<I", data, 80)[0]
    expected_size = 84 + triangle_count * 50
    if expected_size != len(data):
        return None

    mesh = Mesh()
    offset = 84
    for _ in range(triangle_count):
        values = struct.unpack_from("<12f", data, offset)
        base_index = len(mesh.vertices)
        mesh.vertices.append(make_point(values[3:6], scale))
        mesh.vertices.append(make_point(values[6:9], scale))
        mesh.vertices.append(make_point(values[9:12], scale))
        triangle = MeshTriangle()
        triangle.vertex_indices = [base_index, base_index + 1, base_index + 2]
        mesh.triangles.append(triangle)
        offset += 50
    return mesh


def load_ascii_stl(data: bytes, scale) -> Mesh:
    mesh = Mesh()
    pending_vertices = []
    text = data.decode("utf-8", errors="ignore")
    for line in text.splitlines():
        parts = line.strip().split()
        if len(parts) == 4 and parts[0].lower() == "vertex":
            pending_vertices.append(
                [float(parts[1]), float(parts[2]), float(parts[3])])
            if len(pending_vertices) == 3:
                base_index = len(mesh.vertices)
                for vertex in pending_vertices:
                    mesh.vertices.append(make_point(vertex, scale))
                triangle = MeshTriangle()
                triangle.vertex_indices = [
                    base_index, base_index + 1, base_index + 2]
                mesh.triangles.append(triangle)
                pending_vertices = []
    return mesh


def load_stl_mesh(path: str, scale) -> Mesh:
    with open(resolve_mesh_path(path), "rb") as handle:
        data = handle.read()
    mesh = load_binary_stl(data, scale)
    if mesh is None:
        mesh = load_ascii_stl(data, scale)
    if not mesh.triangles:
        raise ValueError(f"No triangles found in mesh: {path}")
    return mesh


def make_collision_object(config: dict) -> CollisionObject:
    obj = CollisionObject()
    obj.id = str(config["id"])
    obj.header.frame_id = str(config.get("frame_id", "world"))
    obj.operation = CollisionObject.ADD
    if str(config["type"]).lower() == "mesh":
        scale = [float(value)
                 for value in config.get("scale", [1.0, 1.0, 1.0])]
        obj.meshes.append(load_stl_mesh(str(config["mesh"]), scale))
        obj.mesh_poses.append(make_pose(config))
    else:
        obj.primitives.append(make_primitive(config))
        obj.primitive_poses.append(make_pose(config))
    return obj


class PlanningSceneApplier(Node):
    def __init__(self):
        super().__init__("openarm_apply_planning_scene")
        self.client = self.create_client(
            ApplyPlanningScene, "/apply_planning_scene")

    def apply_once(self, objects: list[CollisionObject], timeout_sec: float) -> bool:
        if not self.client.wait_for_service(timeout_sec=timeout_sec):
            self.get_logger().error("/apply_planning_scene service is not available.")
            return False

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = objects

        request = ApplyPlanningScene.Request()
        request.scene = scene
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_sec)
        response = future.result()
        return bool(response and response.success)

    def apply_with_retries(
        self, objects: list[CollisionObject], timeout_sec: float, retry_period: float
    ) -> bool:
        deadline = time.monotonic() + timeout_sec
        last_error_time = 0.0
        while time.monotonic() < deadline and rclpy.ok():
            remaining = max(0.1, deadline - time.monotonic())
            if self.apply_once(objects, min(retry_period, remaining)):
                return True
            now = time.monotonic()
            if now - last_error_time > 5.0:
                self.get_logger().warn("Planning scene apply not ready yet; retrying.")
                last_error_time = now
            time.sleep(min(retry_period, max(
                0.1, deadline - time.monotonic())))
        return False


def load_objects(path: str) -> list[CollisionObject]:
    with open(path, "r", encoding="utf-8") as handle:
        config = yaml.safe_load(handle) or {}
    return [make_collision_object(item) for item in config.get("objects", [])]


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--timeout", type=float, default=10.0)
    parser.add_argument("--delay", type=float, default=2.0)
    parser.add_argument("--retry-period", type=float, default=2.0)
    args, _unknown = parser.parse_known_args()
    return args


def main():
    args = parse_args()
    objects = load_objects(args.config)
    if not objects:
        print(f"No collision objects found in {args.config}", file=sys.stderr)
        return 1

    rclpy.init()
    node = PlanningSceneApplier()
    try:
        time.sleep(max(0.0, args.delay))
        if not node.apply_with_retries(objects, args.timeout, args.retry_period):
            node.get_logger().error(
                f"Failed to apply {len(objects)} planning scene object(s)."
            )
            return 1
        node.get_logger().info(
            f"Applied {len(objects)} planning scene object(s).")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
