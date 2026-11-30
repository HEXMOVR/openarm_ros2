import os
import xacro
import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


DEFAULT_PROFILE_VALUES = {
    "description_package": "openarm_description",
    "arm_type": "openarm_v2.0",
    "robot_preset": "right_arm",
    "arm_prefix": "right_",
    "hand": "true",
    "can_fd": "false",
    "motor_protocol": "hexmovr",
    "can_interface": "can0",
    "single_arm_with_body": "false",
    "single_arm_with_body_and_right_arm": "false",
    "moveit_srdf": "",
    "moveit_joint_limits": "",
    "moveit_kinematics": "",
    "moveit_ompl_planning": "",
    "moveit_pilz_planning": "",
    "moveit_pilz_joint_limits": "",
    "moveit_pilz_cartesian_limits": "",
    "moveit_controllers": "",
    "rviz_config_package": "openarm_bimanual_moveit_config",
    "rviz_config": "config/openarm_v1.0/moveit.rviz",
    "planning_scene_objects": "",
    "launch_planning_scene_objects": "false",
    "enable_pilz_sequence": "false",
}


def normalize_profile_value(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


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


def deep_update(base: dict, overlay: dict) -> dict:
    for key, value in overlay.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            deep_update(base[key], value)
        else:
            base[key] = value
    return base


def load_hardware_profile(context: LaunchContext) -> dict[str, str]:
    profile_name = context.perform_substitution(
        LaunchConfiguration("profile")).strip()
    profile_values = DEFAULT_PROFILE_VALUES.copy()
    if not profile_name:
        return profile_values

    profile_path = profile_name
    if not os.path.isabs(profile_path):
        if not profile_path.endswith((".yaml", ".yml")):
            profile_path += ".yaml"
        profile_path = os.path.join(
            get_package_share_directory("openarm_bringup"),
            "config",
            "hardware_profiles",
            profile_path,
        )

    with open(profile_path, "r", encoding="utf-8") as profile_file:
        profile_data = yaml.safe_load(profile_file) or {}

    launch_arguments = profile_data.get("launch_arguments", profile_data)
    profile_values.update(
        {
            str(key): normalize_profile_value(value)
            for key, value in launch_arguments.items()
            if value is not None
        }
    )
    return profile_values


def filter_snap_paths(value: str) -> str:
    if not value:
        return value
    return os.pathsep.join(
        part for part in value.split(os.pathsep) if part and not part.startswith("/snap/")
    )


def ensure_path_entries(value: str, entries: list[str]) -> str:
    parts = [part for part in value.split(os.pathsep) if part] if value else []
    for entry in entries:
        if entry and entry not in parts:
            parts.append(entry)
    return os.pathsep.join(parts)


def resolve_arm_config(arm_type: str) -> tuple[str, str]:
    if any(x in arm_type for x in ("1.0", "10", "1_0")):
        return "openarm_v1.0", "openarm_v10.urdf.xacro"
    return "openarm_v2.0", "openarm_v20.urdf.xacro"


def default_moveit_files(profile_values: dict[str, str]) -> dict[str, str]:
    arm_type = profile_values["arm_type"]
    arm_prefix = profile_values["arm_prefix"]
    if any(x in arm_type for x in ("1.0", "10", "1_0")):
        if arm_prefix == "right":
            return {
                "moveit_srdf": "config/moveit/openarm_v10_right_single.srdf",
                "moveit_joint_limits": "config/moveit/openarm_v10_right_single_joint_limits.yaml",
                "moveit_kinematics": "config/moveit/openarm_v10_single_kinematics.yaml",
                "moveit_ompl_planning": "config/moveit/openarm_v10_single_ompl_planning.yaml",
                "moveit_controllers": "config/moveit/openarm_v10_right_single_moveit_controllers.yaml",
            }
        return {
            "moveit_srdf": "config/moveit/openarm_v10_single.srdf",
            "moveit_joint_limits": "config/moveit/openarm_v10_single_joint_limits.yaml",
            "moveit_kinematics": "config/moveit/openarm_v10_single_kinematics.yaml",
            "moveit_ompl_planning": "config/moveit/openarm_v10_single_ompl_planning.yaml",
            "moveit_controllers": "config/moveit/openarm_v10_single_moveit_controllers.yaml",
        }
    config_dir = "openarm_v2.0"
    return {
        "moveit_srdf": f"config/{config_dir}/openarm_bimanual.srdf",
        "moveit_joint_limits": f"config/{config_dir}/joint_limits.yaml",
        "moveit_kinematics": f"config/{config_dir}/kinematics.yaml",
        "moveit_ompl_planning": f"config/{config_dir}/ompl_planning.yaml",
        "moveit_pilz_planning": "config/moveit/pilz_industrial_motion_planner_planning.yaml",
        "moveit_pilz_joint_limits": "",
        "moveit_pilz_cartesian_limits": f"config/{config_dir}/pilz_cartesian_limits.yaml",
        "moveit_controllers": f"config/{config_dir}/moveit_controllers.yaml",
    }


def moveit_file(profile_values: dict[str, str], name: str) -> str:
    if profile_values.get(name):
        return profile_values[name]
    return default_moveit_files(profile_values)[name]


def build_robot_description(profile_values: dict[str, str]) -> str:
    description_pkg_path = get_package_share_directory(
        profile_values["description_package"])
    folder_name, file_name = resolve_arm_config(profile_values["arm_type"])
    xacro_path = os.path.join(
        description_pkg_path,
        "assets",
        "robot",
        folder_name,
        "urdf",
        file_name,
    )

    mappings = {
        "arm_type": profile_values["arm_type"],
        "bimanual": "false",
        "arm_prefix": profile_values["arm_prefix"],
        "single_arm_with_body": profile_values["single_arm_with_body"],
        "single_arm_with_body_and_right_arm": profile_values[
            "single_arm_with_body_and_right_arm"
        ],
        "ros2_control": "false",
        "use_fake_hardware": "true",
        "hand": profile_values["hand"],
        "motor_protocol": profile_values["motor_protocol"],
        "can_interface": profile_values["can_interface"],
        "can_fd": profile_values["can_fd"],
    }
    if not any(x in profile_values["arm_type"] for x in ("1.0", "10", "1_0")):
        mappings["robot_preset"] = profile_values["robot_preset"]

    robot_doc = xacro.process_file(xacro_path, mappings=mappings)
    return robot_doc.toprettyxml(indent="  ")


def build_moveit_nodes(context: LaunchContext):
    profile_values = load_hardware_profile(context)
    robot_description = {
        "robot_description": build_robot_description(profile_values)}
    config_package = context.perform_substitution(
        LaunchConfiguration("config_package"))

    robot_description_semantic = {
        "robot_description_semantic": load_file(
            config_package, moveit_file(profile_values, "moveit_srdf")
        )
    }
    robot_description_kinematics = load_yaml(
        config_package, moveit_file(profile_values, "moveit_kinematics")
    )
    robot_description_planning = {
        "robot_description_planning": load_yaml(
            config_package, moveit_file(profile_values, "moveit_joint_limits")
        )
    }
    ompl_planning_file = moveit_file(profile_values, "moveit_ompl_planning")
    ompl_planning = (
        load_yaml(config_package, ompl_planning_file)
        if ompl_planning_file
        else {}
    )
    moveit_controllers = load_yaml(
        config_package, moveit_file(profile_values, "moveit_controllers")
    )
    enable_pilz_sequence = (
        context.perform_substitution(
            LaunchConfiguration("enable_pilz_sequence")).lower()
        == "true"
        or profile_values.get("enable_pilz_sequence", "false").lower() == "true"
    )
    planning_pipelines = ["ompl"]
    pilz_planning = {}
    pilz_capabilities = {}
    if enable_pilz_sequence:
        pilz_planning_file = moveit_file(
            profile_values, "moveit_pilz_planning")
        pilz_planning = load_yaml(config_package, pilz_planning_file)
        planning_pipelines.append("pilz_industrial_motion_planner")

        pilz_joint_limits_file = profile_values.get(
            "moveit_pilz_joint_limits", "")
        if pilz_joint_limits_file:
            deep_update(
                robot_description_planning["robot_description_planning"],
                load_yaml(config_package, pilz_joint_limits_file),
            )

        pilz_cartesian_limits_file = moveit_file(
            profile_values, "moveit_pilz_cartesian_limits"
        )
        if pilz_cartesian_limits_file:
            deep_update(
                robot_description_planning["robot_description_planning"],
                load_yaml(config_package, pilz_cartesian_limits_file)
            )

        pilz_capabilities = {
            "capabilities": (
                "pilz_industrial_motion_planner/MoveGroupSequenceAction "
                "pilz_industrial_motion_planner/MoveGroupSequenceService"
            )
        }
    default_planning_pipeline = context.perform_substitution(
        LaunchConfiguration("default_planning_pipeline")
    )
    planning_pipeline = {
        "planning_pipelines": planning_pipelines,
        "default_planning_pipeline": default_planning_pipeline,
    }
    trajectory_execution = {
        "trajectory_execution.allowed_start_tolerance": 0.02,
    }
    planning_scene_monitor = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }

    common_params = [
        robot_description,
        robot_description_semantic,
        robot_description_kinematics,
        robot_description_planning,
        ompl_planning,
        pilz_planning,
        moveit_controllers,
        planning_pipeline,
        pilz_capabilities,
        trajectory_execution,
        planning_scene_monitor,
    ]

    rviz_config = os.path.join(
        get_package_share_directory(profile_values["rviz_config_package"]),
        profile_values["rviz_config"],
    )
    planning_scene_objects = profile_values.get("planning_scene_objects", "")
    planning_scene_object_nodes = []
    if (
        profile_values.get("launch_planning_scene_objects",
                           "false").lower() == "true"
        and planning_scene_objects
    ):
        object_config = planning_scene_objects
        if not os.path.isabs(object_config):
            object_config = os.path.join(
                get_package_share_directory("openarm_bringup"), object_config
            )
        planning_scene_object_nodes.append(
            Node(
                package="openarm_bringup",
                executable="openarm_apply_planning_scene.py",
                arguments=["--config", object_config,
                           "--delay", "5.0", "--timeout", "60.0"],
                output="screen",
            )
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
                f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')} "
                f"ROS_LOCALHOST_ONLY={os.environ.get('ROS_LOCALHOST_ONLY', '0')} "
                f"RMW_IMPLEMENTATION={os.environ.get('RMW_IMPLEMENTATION', '')} "
                f"FASTRTPS_DEFAULT_PROFILES_FILE={os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', '')} "
                f"CYCLONEDDS_URI={os.environ.get('CYCLONEDDS_URI', '')} "
                f"AMENT_PREFIX_PATH={cleaned_ament_prefix} "
                f"COLCON_PREFIX_PATH={cleaned_colcon_prefix} "
                f"CMAKE_PREFIX_PATH={cleaned_cmake_prefix} "
                f"PYTHONPATH={cleaned_pythonpath} "
                f"LD_LIBRARY_PATH={cleaned_ld_library_path} "
                f"QT_PLUGIN_PATH={cleaned_qt_plugin_path}"
            ),
            condition=IfCondition(LaunchConfiguration("launch_rviz")),
        ),
    ] + planning_scene_object_nodes


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument("profile", default_value=""),
        DeclareLaunchArgument(
            "config_package", default_value="openarm_bringup"),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
        DeclareLaunchArgument("default_planning_pipeline",
                              default_value="ompl"),
        DeclareLaunchArgument("enable_pilz_sequence", default_value="false"),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=build_moveit_nodes)])
