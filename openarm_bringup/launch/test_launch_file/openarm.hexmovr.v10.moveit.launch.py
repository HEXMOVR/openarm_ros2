import os
import xacro
import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def load_file(package_name: str, relative_path: str) -> str:
    package_path = get_package_share_directory(package_name)
    full_path = os.path.join(package_path, relative_path)
    with open(full_path, "r", encoding="utf-8") as handle:
        return handle.read()


def load_yaml(package_name: str, relative_path: str):
    package_path = get_package_share_directory(package_name)
    full_path = os.path.join(package_path, relative_path)
    with open(full_path, "r", encoding="utf-8") as handle:
        return yaml.safe_load(handle)


def filter_snap_paths(value: str) -> str:
    if not value:
        return value
    parts = [part for part in value.split(
        os.pathsep) if part and not part.startswith("/snap/")]
    return os.pathsep.join(parts)


def ensure_path_entries(value: str, entries: list[str]) -> str:
    parts = [part for part in value.split(os.pathsep) if part] if value else []
    for entry in entries:
        if entry and entry not in parts:
            parts.append(entry)
    return os.pathsep.join(parts)


def build_moveit_nodes(context: LaunchContext):
    description_pkg_path = get_package_share_directory("openarm_description")
    xacro_path = os.path.join(
        description_pkg_path,
        "assets",
        "robot",
        "openarm_v1.0",
        "urdf",
        "openarm_v10.urdf.xacro",
    )

    robot_doc = xacro.process_file(
        xacro_path,
        mappings={
            "arm_type": "v10",
            "bimanual": "false",
            "single_arm_with_body": "false",
            "single_arm_with_body_and_right_arm": "true",
            "ros2_control": "false",
            "use_fake_hardware": "true",
            "hand": "false",
        },
    )

    base_xyz = [
        float(context.perform_substitution(LaunchConfiguration("base_x"))),
        float(context.perform_substitution(LaunchConfiguration("base_y"))),
        float(context.perform_substitution(LaunchConfiguration("base_z"))),
    ]
    base_rpy = [
        float(context.perform_substitution(LaunchConfiguration("base_roll"))),
        float(context.perform_substitution(LaunchConfiguration("base_pitch"))),
        float(context.perform_substitution(LaunchConfiguration("base_yaw"))),
    ]

    for joint in robot_doc.getElementsByTagName("joint"):
        parent_nodes = joint.getElementsByTagName("parent")
        child_nodes = joint.getElementsByTagName("child")
        if not parent_nodes or not child_nodes:
            continue
        if parent_nodes[0].getAttribute("link") != "world":
            continue
        if child_nodes[0].getAttribute("link") != "openarm_link0":
            continue
        origin_nodes = joint.getElementsByTagName("origin")
        if origin_nodes:
            origin_node = origin_nodes[0]
        else:
            origin_node = robot_doc.createElement("origin")
            joint.appendChild(origin_node)
        origin_node.setAttribute(
            "xyz", f"{base_xyz[0]} {base_xyz[1]} {base_xyz[2]}")
        origin_node.setAttribute(
            "rpy", f"{base_rpy[0]} {base_rpy[1]} {base_rpy[2]}")
        break

    robot_description = {
        "robot_description": robot_doc.toprettyxml(indent="  ")}
    robot_description_semantic = {
        "robot_description_semantic": load_file(
            "openarm_bringup", "config/moveit/openarm_v10_single.srdf"
        )
    }
    robot_description_kinematics = load_yaml(
        "openarm_bringup", "config/moveit/openarm_v10_single_kinematics.yaml"
    )
    robot_description_planning = {
        "robot_description_planning": load_yaml(
            "openarm_bringup", "config/moveit/openarm_v10_single_joint_limits.yaml"
        )
    }
    ompl_planning = load_yaml(
        "openarm_bringup", "config/moveit/openarm_v10_single_ompl_planning.yaml"
    )
    moveit_controllers = load_yaml(
        "openarm_bringup", "config/moveit/openarm_v10_single_moveit_controllers.yaml"
    )
    planning_pipeline = {
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
    }
    trajectory_execution = {
        "trajectory_execution.allowed_start_tolerance": 0.02,
    }

    common_params = [
        robot_description,
        robot_description_semantic,
        robot_description_kinematics,
        robot_description_planning,
        ompl_planning,
        moveit_controllers,
        planning_pipeline,
        trajectory_execution,
    ]

    rviz_config = os.path.join(
        get_package_share_directory("openarm_bimanual_moveit_config"),
        "config",
        "openarm_v1.0",
        "moveit.rviz",
    )

    rviz_runtime_dir = os.environ.get(
        "XDG_RUNTIME_DIR", "/tmp/runtime-" + os.environ.get("USER", "user")
    )
    cleaned_path = ensure_path_entries(
        filter_snap_paths(os.environ.get("PATH", "")),
        ["/usr/bin", "/bin", "/usr/sbin", "/sbin", "/opt/ros/humble/bin"],
    )
    cleaned_ament_prefix = ensure_path_entries(
        filter_snap_paths(os.environ.get("AMENT_PREFIX_PATH", "")),
        ["/opt/ros/humble"],
    )
    cleaned_colcon_prefix = ensure_path_entries(
        filter_snap_paths(os.environ.get("COLCON_PREFIX_PATH", "")),
        ["/opt/ros/humble"],
    )
    cleaned_cmake_prefix = ensure_path_entries(
        filter_snap_paths(os.environ.get("CMAKE_PREFIX_PATH", "")),
        ["/opt/ros/humble"],
    )
    cleaned_pythonpath = ensure_path_entries(
        filter_snap_paths(os.environ.get("PYTHONPATH", "")),
        ["/opt/ros/humble/lib/python3.10/site-packages"],
    )
    cleaned_ld_library_path = ensure_path_entries(
        filter_snap_paths(os.environ.get("LD_LIBRARY_PATH", "")),
        [
            "/opt/ros/humble/lib",
            "/opt/ros/humble/lib/x86_64-linux-gnu",
            "/opt/ros/humble/opt/rviz_ogre_vendor/lib",
            "/usr/lib/x86_64-linux-gnu",
            "/lib/x86_64-linux-gnu",
        ],
    )
    cleaned_qt_plugin_path = ensure_path_entries(
        filter_snap_paths(os.environ.get("QT_PLUGIN_PATH", "")),
        ["/usr/lib/x86_64-linux-gnu/qt5/plugins"],
    )

    return [
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=common_params,
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_config],
            output="screen",
            parameters=common_params,
            prefix=(
                "env -i "
                f"HOME={os.environ.get('HOME', '')} "
                f"USER={os.environ.get('USER', '')} "
                f"SHELL={os.environ.get('SHELL', '/bin/bash')} "
                f"DISPLAY={os.environ.get('DISPLAY', '')} "
                f"XAUTHORITY={os.environ.get('XAUTHORITY', '')} "
                f"XDG_RUNTIME_DIR={rviz_runtime_dir} "
                f"PATH={cleaned_path} "
                f"ROS_DISTRO={os.environ.get('ROS_DISTRO', 'humble')} "
                f"ROS_VERSION={os.environ.get('ROS_VERSION', '2')} "
                f"ROS_PYTHON_VERSION={os.environ.get('ROS_PYTHON_VERSION', '3')} "
                f"AMENT_PREFIX_PATH={cleaned_ament_prefix} "
                f"COLCON_PREFIX_PATH={cleaned_colcon_prefix} "
                f"CMAKE_PREFIX_PATH={cleaned_cmake_prefix} "
                f"PYTHONPATH={cleaned_pythonpath} "
                f"LD_LIBRARY_PATH={cleaned_ld_library_path} "
                f"QT_PLUGIN_PATH={cleaned_qt_plugin_path}"
            ),
            condition=IfCondition(LaunchConfiguration("launch_rviz")),
        ),
    ]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument("base_x", default_value="0.0"),
        DeclareLaunchArgument("base_y", default_value="0.0"),
        DeclareLaunchArgument("base_z", default_value="0.8"),
        DeclareLaunchArgument("base_roll", default_value="-1.57079632679"),
        DeclareLaunchArgument("base_pitch", default_value="0.0"),
        DeclareLaunchArgument("base_yaw", default_value="0.0"),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
    ]
    rviz_runtime_dir = os.environ.get(
        "XDG_RUNTIME_DIR", "/tmp/runtime-" + os.environ.get("USER", "user")
    )
    cleaned_path = ensure_path_entries(
        filter_snap_paths(os.environ.get("PATH", "")),
        ["/usr/bin", "/bin", "/usr/sbin", "/sbin", "/opt/ros/humble/bin"],
    )
    cleaned_ament_prefix = ensure_path_entries(
        filter_snap_paths(os.environ.get("AMENT_PREFIX_PATH", "")),
        ["/opt/ros/humble"],
    )
    cleaned_colcon_prefix = ensure_path_entries(
        filter_snap_paths(os.environ.get("COLCON_PREFIX_PATH", "")),
        ["/opt/ros/humble"],
    )
    cleaned_cmake_prefix = ensure_path_entries(
        filter_snap_paths(os.environ.get("CMAKE_PREFIX_PATH", "")),
        ["/opt/ros/humble"],
    )
    cleaned_pythonpath = ensure_path_entries(
        filter_snap_paths(os.environ.get("PYTHONPATH", "")),
        ["/opt/ros/humble/lib/python3.10/site-packages"],
    )
    cleaned_ld_library_path = ensure_path_entries(
        filter_snap_paths(os.environ.get("LD_LIBRARY_PATH", "")),
        [
            "/opt/ros/humble/lib",
            "/opt/ros/humble/lib/x86_64-linux-gnu",
            "/opt/ros/humble/opt/rviz_ogre_vendor/lib",
            "/usr/lib/x86_64-linux-gnu",
            "/lib/x86_64-linux-gnu",
        ],
    )
    cleaned_qt_plugin_path = ensure_path_entries(
        filter_snap_paths(os.environ.get("QT_PLUGIN_PATH", "")),
        ["/usr/lib/x86_64-linux-gnu/qt5/plugins"],
    )

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=build_moveit_nodes)])
