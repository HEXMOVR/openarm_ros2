# Copyright 2025 Enactic, Inc.
# Copyright 2024 Stogl Robotics Consulting UG (haftungsbeschränkt)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
import xacro
import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, TimerAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# All accepted arm_type values
VALID_ARM_TYPES = {
    "v1.0", "v10", "v1_0", "openarm_v1.0", "openarm_v10", "openarm_v1_0",
    "v2.0", "v20", "v2_0", "openarm_v2.0", "openarm_v20", "openarm_v2_0",
}

DEFAULT_LAUNCH_ARGUMENTS = {
    "description_package": "openarm_description",
    "description_file": "v20.urdf.xacro",
    "arm_type": "openarm_v2.0",
    "use_fake_hardware": "true",
    "robot_controller": "joint_trajectory_controller",
    "runtime_config_package": "openarm_bringup",
    "arm_prefix": "",
    "right_can_interface": "can0",
    "left_can_interface": "can1",
    "motor_protocol": "hexmovr",
    "hand": "true",
    "can_fd": "false",
    "enable_motor_output": "false",
    "controllers_file": "openarm_bimanual_hexmovr_controllers.yaml",
}

for i in range(1, 8):
    DEFAULT_LAUNCH_ARGUMENTS[f"kp{i}"] = ""
    DEFAULT_LAUNCH_ARGUMENTS[f"kd{i}"] = ""

_PROFILE_CACHE = {}


def normalize_profile_value(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def load_hardware_profile(context: LaunchContext, profile) -> dict[str, str]:
    profile_name = context.perform_substitution(profile).strip()
    if not profile_name:
        return {}
    if profile_name in _PROFILE_CACHE:
        return _PROFILE_CACHE[profile_name]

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

    profile_values = profile_data.get("launch_arguments", profile_data)
    normalized = {
        str(key): normalize_profile_value(value)
        for key, value in profile_values.items()
        if value is not None
    }
    _PROFILE_CACHE[profile_name] = normalized
    return normalized


def launch_value(
    context: LaunchContext,
    launch_config,
    name: str,
    profile_values: dict[str, str],
) -> str:
    value = context.perform_substitution(launch_config)
    profile_value = profile_values.get(name)
    if profile_value is None:
        return value
    default_value = DEFAULT_LAUNCH_ARGUMENTS.get(name)
    if default_value is not None and value != default_value:
        return value
    return profile_value


def resolve_arm_config(arm_type_str: str) -> tuple[str, str]:
    """
    Resolve folder name and xacro file name from arm_type.
    Accepts: v1.0, v10, v1_0, openarm_v1.0, openarm_v10, openarm_v1_0 (and v2.0 variants)
    Raises ValueError if arm_type is not recognized.
    """
    if arm_type_str not in VALID_ARM_TYPES:
        raise ValueError(
            f"Invalid arm_type: '{arm_type_str}'. "
            f"Please specify openarm_v1.0 or openarm_v2.0."
        )
    if any(x in arm_type_str for x in ("1.0", "10", "1_0")):
        return "openarm_v1.0", "openarm_v10.urdf.xacro"
    return "openarm_v2.0", "openarm_v20.urdf.xacro"


def namespace_from_context(context, arm_prefix):
    arm_prefix_str = context.perform_substitution(arm_prefix)
    if arm_prefix_str:
        return arm_prefix_str.strip('/')
    return None


def generate_robot_description(context: LaunchContext, profile, description_package, description_file,
                               arm_type, use_fake_hardware, right_can_interface,
                               left_can_interface, motor_protocol, hand, can_fd,
                               enable_motor_output, kp_values, kd_values):
    """Generate robot description using xacro processing."""
    profile_values = load_hardware_profile(context, profile)
    description_package_str = launch_value(
        context, description_package, "description_package", profile_values
    )
    arm_type_str = launch_value(context, arm_type, "arm_type", profile_values)
    use_fake_hardware_str = launch_value(
        context, use_fake_hardware, "use_fake_hardware", profile_values
    )
    right_can_interface_str = launch_value(
        context, right_can_interface, "right_can_interface", profile_values
    )
    left_can_interface_str = launch_value(
        context, left_can_interface, "left_can_interface", profile_values
    )
    motor_protocol_str = launch_value(
        context, motor_protocol, "motor_protocol", profile_values
    )
    hand_str = launch_value(context, hand, "hand", profile_values)
    can_fd_str = launch_value(context, can_fd, "can_fd", profile_values)
    enable_motor_output_str = launch_value(
        context, enable_motor_output, "enable_motor_output", profile_values
    )
    kp_value_strs = [
        launch_value(context, value, f"kp{i}", profile_values)
        for i, value in enumerate(kp_values, start=1)
    ]
    kd_value_strs = [
        launch_value(context, value, f"kd{i}", profile_values)
        for i, value in enumerate(kd_values, start=1)
    ]

    folder_name, file_name = resolve_arm_config(arm_type_str)

    xacro_path = os.path.join(
        get_package_share_directory(description_package_str),
        "assets", "robot", folder_name, "urdf", file_name
    )

    robot_description = xacro.process_file(
        xacro_path,
        mappings={
            "arm_type": arm_type_str,
            "bimanual": "true",
            "use_fake_hardware": use_fake_hardware_str,
            "ros2_control": "true",
            "right_can_interface": right_can_interface_str,
            "left_can_interface": left_can_interface_str,
            "motor_protocol": motor_protocol_str,
            "hand": hand_str,
            "can_fd": can_fd_str,
            "enable_motor_output": enable_motor_output_str,
            **{f"kp{i + 1}": value for i, value in enumerate(kp_value_strs)},
            **{f"kd{i + 1}": value for i, value in enumerate(kd_value_strs)},
        }
    ).toprettyxml(indent="  ")

    return robot_description


def robot_nodes_spawner(context: LaunchContext, profile, description_package, description_file,
                        arm_type, use_fake_hardware, runtime_config_package, controllers_file,
                        right_can_interface, left_can_interface, arm_prefix,
                        motor_protocol, hand, can_fd, enable_motor_output,
                        kp_values, kd_values):
    """Spawn both robot state publisher and control nodes with shared robot description."""
    namespace = namespace_from_context(context, arm_prefix)
    profile_values = load_hardware_profile(context, profile)

    robot_description = generate_robot_description(
        context, profile, description_package, description_file, arm_type,
        use_fake_hardware, right_can_interface, left_can_interface,
        motor_protocol, hand, can_fd, enable_motor_output, kp_values, kd_values,
    )

    runtime_config_package_str = launch_value(
        context, runtime_config_package, "runtime_config_package", profile_values
    )
    controllers_file_str = launch_value(
        context, controllers_file, "controllers_file", profile_values
    )
    if not os.path.isabs(controllers_file_str):
        controllers_file_str = os.path.join(
            get_package_share_directory(runtime_config_package_str),
            "config",
            "controllers",
            controllers_file_str,
        )
    robot_description_param = {"robot_description": robot_description}

    if namespace:
        controllers_file_str = controllers_file_str.replace(
            "openarm_bimanual_controllers.yaml",
            "openarm_bimanual_controllers_namespaced.yaml"
        )

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        namespace=namespace,
        parameters=[robot_description_param],
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="both",
        namespace=namespace,
        parameters=[robot_description_param, controllers_file_str],
    )

    return [robot_state_pub_node, control_node]


def controller_spawner(context: LaunchContext, robot_controller, arm_prefix):
    """Spawn controller based on robot_controller argument."""
    namespace = namespace_from_context(context, arm_prefix)
    controller_manager_ref = (
        f"/{namespace}/controller_manager" if namespace else "/controller_manager"
    )

    robot_controller_str = context.perform_substitution(robot_controller)

    if robot_controller_str == "forward_position_controller":
        robot_controller_left = "left_forward_position_controller"
        robot_controller_right = "right_forward_position_controller"
    elif robot_controller_str == "joint_trajectory_controller":
        robot_controller_left = "left_joint_trajectory_controller"
        robot_controller_right = "right_joint_trajectory_controller"
    else:
        raise ValueError(f"Unknown robot_controller: {robot_controller_str}")

    return [
        Node(
            package="controller_manager",
            executable="spawner",
            namespace=namespace,
            arguments=[robot_controller_left, robot_controller_right,
                       "-c", controller_manager_ref],
        )
    ]


def gripper_controller_spawner(context: LaunchContext, arm_prefix, hand):
    hand_str = context.perform_substitution(hand).strip().lower()
    if hand_str != "true":
        return []

    namespace = namespace_from_context(context, arm_prefix)
    controller_manager_ref = (
        f"/{namespace}/controller_manager" if namespace else "/controller_manager"
    )

    return [
        Node(
            package="controller_manager",
            executable="spawner",
            namespace=namespace,
            arguments=[
                "left_gripper_controller", "right_gripper_controller",
                "-c", controller_manager_ref
            ],
        )
    ]


def generate_launch_description():
    """Generate launch description for OpenArm bimanual configuration."""

    declared_arguments = [
        DeclareLaunchArgument(
            "profile",
            default_value="",
            description="Optional hardware profile YAML under openarm_bringup/config/hardware_profiles, without extension.",
        ),
        DeclareLaunchArgument(
            "description_package",
            default_value=DEFAULT_LAUNCH_ARGUMENTS["description_package"],
            description="Description package with robot URDF/xacro files.",
        ),
        DeclareLaunchArgument(
            "description_file",
            default_value=DEFAULT_LAUNCH_ARGUMENTS["description_file"],
            description="URDF/XACRO description file with the robot.",
        ),
        DeclareLaunchArgument(
            "arm_type",
            default_value=DEFAULT_LAUNCH_ARGUMENTS["arm_type"],
            description="Arm type. Accepts: v1.0, v10, openarm_v1.0, v2.0, v20, openarm_v2.0, etc.",
        ),
        DeclareLaunchArgument(
            "use_fake_hardware",
            default_value=DEFAULT_LAUNCH_ARGUMENTS["use_fake_hardware"],
            description="Use fake hardware instead of real hardware.",
        ),
        DeclareLaunchArgument(
            "robot_controller",
            default_value="joint_trajectory_controller",
            choices=["forward_position_controller",
                     "joint_trajectory_controller"],
            description="Robot controller to start.",
        ),
        DeclareLaunchArgument(
            "runtime_config_package",
            default_value=DEFAULT_LAUNCH_ARGUMENTS["runtime_config_package"],
            description="Package with the controller's configuration in config folder.",
        ),
        DeclareLaunchArgument(
            "arm_prefix",
            default_value=DEFAULT_LAUNCH_ARGUMENTS["arm_prefix"],
            description="Prefix for the arm for topic namespacing.",
        ),
        DeclareLaunchArgument(
            "right_can_interface",
            default_value=DEFAULT_LAUNCH_ARGUMENTS["right_can_interface"],
            description="CAN interface to use for the right arm.",
        ),
        DeclareLaunchArgument(
            "left_can_interface",
            default_value=DEFAULT_LAUNCH_ARGUMENTS["left_can_interface"],
            description="CAN interface to use for the left arm.",
        ),
        DeclareLaunchArgument(
            "motor_protocol",
            default_value=DEFAULT_LAUNCH_ARGUMENTS["motor_protocol"],
            description="Motor protocol to use: damiao or hexmovr.",
        ),
        DeclareLaunchArgument(
            "hand",
            default_value=DEFAULT_LAUNCH_ARGUMENTS["hand"],
            description="Whether to include the gripper hardware and finger joints.",
        ),
        DeclareLaunchArgument(
            "can_fd",
            default_value=DEFAULT_LAUNCH_ARGUMENTS["can_fd"],
            description="Whether to enable CAN-FD on the hardware path.",
        ),
        DeclareLaunchArgument(
            "enable_motor_output",
            default_value=DEFAULT_LAUNCH_ARGUMENTS["enable_motor_output"],
            description="Whether the hardware interface should actively send motor commands.",
        ),
        DeclareLaunchArgument(
            "kp1",
            default_value="",
            description="Optional override for joint 1 MIT Kp on both arms. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kp2",
            default_value="",
            description="Optional override for joint 2 MIT Kp on both arms. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kp3",
            default_value="",
            description="Optional override for joint 3 MIT Kp on both arms. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kp4",
            default_value="",
            description="Optional override for joint 4 MIT Kp on both arms. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kp5",
            default_value="",
            description="Optional override for joint 5 MIT Kp on both arms. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kp6",
            default_value="",
            description="Optional override for joint 6 MIT Kp on both arms. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kp7",
            default_value="",
            description="Optional override for joint 7 MIT Kp on both arms. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kd1",
            default_value="",
            description="Optional override for joint 1 MIT Kd on both arms. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kd2",
            default_value="",
            description="Optional override for joint 2 MIT Kd on both arms. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kd3",
            default_value="",
            description="Optional override for joint 3 MIT Kd on both arms. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kd4",
            default_value="",
            description="Optional override for joint 4 MIT Kd on both arms. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kd5",
            default_value="",
            description="Optional override for joint 5 MIT Kd on both arms. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kd6",
            default_value="",
            description="Optional override for joint 6 MIT Kd on both arms. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kd7",
            default_value="",
            description="Optional override for joint 7 MIT Kd on both arms. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "controllers_file",
            default_value=DEFAULT_LAUNCH_ARGUMENTS["controllers_file"],
            description="Controllers file to use.",
        ),
    ]

    profile = LaunchConfiguration("profile")
    description_package = LaunchConfiguration("description_package")
    description_file = LaunchConfiguration("description_file")
    arm_type = LaunchConfiguration("arm_type")
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")
    robot_controller = LaunchConfiguration("robot_controller")
    runtime_config_package = LaunchConfiguration("runtime_config_package")
    controllers_file = LaunchConfiguration("controllers_file")
    right_can_interface = LaunchConfiguration("right_can_interface")
    left_can_interface = LaunchConfiguration("left_can_interface")
    arm_prefix = LaunchConfiguration("arm_prefix")
    motor_protocol = LaunchConfiguration("motor_protocol")
    hand = LaunchConfiguration("hand")
    can_fd = LaunchConfiguration("can_fd")
    enable_motor_output = LaunchConfiguration("enable_motor_output")
    kp_values = [LaunchConfiguration(f"kp{i}") for i in range(1, 8)]
    kd_values = [LaunchConfiguration(f"kd{i}") for i in range(1, 8)]

    robot_nodes_spawner_func = OpaqueFunction(
        function=robot_nodes_spawner,
        args=[profile, description_package, description_file, arm_type,
              use_fake_hardware, runtime_config_package, controllers_file,
              right_can_interface, left_can_interface, arm_prefix,
              motor_protocol, hand, can_fd, enable_motor_output,
              kp_values, kd_values]
    )

    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare(description_package), "rviz", "bimanual.rviz"]
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
    )

    joint_state_broadcaster_spawner = OpaqueFunction(
        function=lambda context: [Node(
            package="controller_manager",
            executable="spawner",
            namespace=namespace_from_context(context, arm_prefix),
            arguments=[
                "joint_state_broadcaster",
                "--controller-manager",
                f"/{namespace_from_context(context, arm_prefix)}/controller_manager"
                if namespace_from_context(context, arm_prefix)
                else "/controller_manager"
            ],
        )]
    )

    controller_spawner_func = OpaqueFunction(
        function=controller_spawner,
        args=[robot_controller, arm_prefix]
    )

    gripper_controller_spawner_func = OpaqueFunction(
        function=gripper_controller_spawner,
        args=[arm_prefix, hand]
    )

    LAUNCH_DELAY_SECONDS = 1.0

    return LaunchDescription(
        declared_arguments + [
            robot_nodes_spawner_func,
            rviz_node,
            TimerAction(period=LAUNCH_DELAY_SECONDS, actions=[
                        joint_state_broadcaster_spawner]),
            TimerAction(period=LAUNCH_DELAY_SECONDS,
                        actions=[controller_spawner_func]),
            TimerAction(period=LAUNCH_DELAY_SECONDS, actions=[
                        gripper_controller_spawner_func]),
        ]
    )
