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
from launch.actions import DeclareLaunchArgument, TimerAction, OpaqueFunction, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

VALID_ARM_TYPES = {
    "v1.0", "v10", "v1_0", "openarm_v1.0", "openarm_v10", "openarm_v1_0",
    "v2.0", "v20", "v2_0", "openarm_v2.0", "openarm_v20", "openarm_v2_0",
}

DEFAULT_LAUNCH_ARGUMENTS = {
    "description_package": "openarm_description",
    "arm_type": "openarm_v2.0",
    "robot_preset": "right_arm",
    "use_fake_hardware": "true",
    "robot_controller": "joint_trajectory_controller",
    "runtime_config_package": "openarm_bringup",
    "controllers_file": "openarm_right_arm_hexmovr_controllers.yaml",
    "can_interface": "can0",
    "motor_protocol": "hexmovr",
    "hand": "true",
    "can_fd": "false",
    "return_to_zero_on_activate": "false",
    "enable_motor_output": "false",
    "arm_prefix": "right_",
    "single_arm_with_body": "false",
    "single_arm_with_body_and_right_arm": "false",
    "launch_rviz": "true",
    "rviz_config": "arm_only.rviz",
    "base_x": "0.0",
    "base_y": "0.0",
    "base_z": "0.0",
    "base_roll": "0.0",
    "base_pitch": "0.0",
    "base_yaw": "0.0",
}

for i in range(1, 8):
    DEFAULT_LAUNCH_ARGUMENTS[f"kp{i}"] = ""
    DEFAULT_LAUNCH_ARGUMENTS[f"kd{i}"] = ""
    DEFAULT_LAUNCH_ARGUMENTS[f"joint{i}_send_can_id"] = ""
    DEFAULT_LAUNCH_ARGUMENTS[f"joint{i}_recv_can_id"] = ""
    DEFAULT_LAUNCH_ARGUMENTS[f"joint{i}_enable_output"] = "true"

for name in (
    "gripper_send_can_id",
    "gripper_recv_can_id",
):
    DEFAULT_LAUNCH_ARGUMENTS[name] = ""

_PROFILE_CACHE = {}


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
    if arm_type_str not in VALID_ARM_TYPES:
        raise ValueError(
            f"Invalid arm_type: '{arm_type_str}'. "
            "Please specify openarm_v1.0 or openarm_v2.0."
        )
    if any(x in arm_type_str for x in ("1.0", "10", "1_0")):
        return "openarm_v1.0", "openarm_v10.urdf.xacro"
    return "openarm_v2.0", "openarm_v20.urdf.xacro"


def generate_robot_description(
    context: LaunchContext,
    profile,
    description_package,
    arm_type,
    use_fake_hardware,
    can_interface,
    motor_protocol,
    hand,
    can_fd,
    return_to_zero_on_activate,
    enable_motor_output,
    robot_preset,
    arm_prefix,
    kp_values,
    kd_values,
    joint_send_can_ids,
    joint_recv_can_ids,
    gripper_send_can_id,
    gripper_recv_can_id,
    joint_enable_outputs,
    base_mount_values,
):
    profile_values = load_hardware_profile(context, profile)
    description_package_str = launch_value(
        context, description_package, "description_package", profile_values)
    arm_type_str = launch_value(context, arm_type, "arm_type", profile_values)
    use_fake_hardware_str = launch_value(
        context, use_fake_hardware, "use_fake_hardware", profile_values)
    can_interface_str = launch_value(
        context, can_interface, "can_interface", profile_values)
    motor_protocol_str = launch_value(
        context, motor_protocol, "motor_protocol", profile_values)
    hand_str = launch_value(context, hand, "hand", profile_values)
    can_fd_str = launch_value(context, can_fd, "can_fd", profile_values)
    return_to_zero_on_activate_str = launch_value(
        context, return_to_zero_on_activate, "return_to_zero_on_activate", profile_values
    )
    enable_motor_output_str = launch_value(
        context, enable_motor_output, "enable_motor_output", profile_values)
    robot_preset_str = launch_value(
        context, robot_preset, "robot_preset", profile_values)
    arm_prefix_str = launch_value(
        context, arm_prefix, "arm_prefix", profile_values)
    kp_value_strs = [
        launch_value(context, value, f"kp{i}", profile_values)
        for i, value in enumerate(kp_values, start=1)
    ]
    kd_value_strs = [
        launch_value(context, value, f"kd{i}", profile_values)
        for i, value in enumerate(kd_values, start=1)
    ]
    joint_send_can_id_strs = [
        launch_value(context, value, f"joint{i}_send_can_id", profile_values)
        for i, value in enumerate(joint_send_can_ids, start=1)
    ]
    joint_recv_can_id_strs = [
        launch_value(context, value, f"joint{i}_recv_can_id", profile_values)
        for i, value in enumerate(joint_recv_can_ids, start=1)
    ]
    gripper_send_can_id_str = launch_value(
        context, gripper_send_can_id, "gripper_send_can_id", profile_values)
    gripper_recv_can_id_str = launch_value(
        context, gripper_recv_can_id, "gripper_recv_can_id", profile_values)
    joint_enable_output_strs = [
        launch_value(context, value, f"joint{i}_enable_output", profile_values)
        for i, value in enumerate(joint_enable_outputs, start=1)
    ]
    folder_name, file_name = resolve_arm_config(arm_type_str)
    xacro_path = os.path.join(
        get_package_share_directory(description_package_str),
        "assets", "robot", folder_name, "urdf", file_name
    )

    mappings = {
        "arm_type": arm_type_str,
        "use_fake_hardware": use_fake_hardware_str,
        "motor_protocol": motor_protocol_str,
        "hand": hand_str,
        "can_fd": can_fd_str,
        "return_to_zero_on_activate": return_to_zero_on_activate_str,
        "enable_motor_output": enable_motor_output_str,
        **{f"kp{i + 1}": value for i, value in enumerate(kp_value_strs)},
        **{f"kd{i + 1}": value for i, value in enumerate(kd_value_strs)},
        **{f"joint{i + 1}_send_can_id": value for i, value in enumerate(joint_send_can_id_strs)},
        **{f"joint{i + 1}_recv_can_id": value for i, value in enumerate(joint_recv_can_id_strs)},
        "gripper_send_can_id": gripper_send_can_id_str,
        "gripper_recv_can_id": gripper_recv_can_id_str,
        **{f"joint{i + 1}_enable_output": value for i, value in enumerate(joint_enable_output_strs)},
    }

    if any(x in arm_type_str for x in ("1.0", "10", "1_0")):
        mappings.update({
            "body_type": "v10",
            "bimanual": "false",
            "ros2_control": "true",
            "can_interface": can_interface_str,
            "arm_prefix": arm_prefix_str,
            "single_arm_with_body": launch_value(
                context, LaunchConfiguration("single_arm_with_body"),
                "single_arm_with_body", profile_values
            ),
            "single_arm_with_body_and_right_arm": launch_value(
                context, LaunchConfiguration(
                    "single_arm_with_body_and_right_arm"),
                "single_arm_with_body_and_right_arm", profile_values
            ),
        })
    else:
        mappings.update({
            "bimanual": "false",
            "robot_preset": robot_preset_str,
            "can_interface": can_interface_str,
            "arm_prefix": arm_prefix_str,
        })

    doc = xacro.process_file(xacro_path, mappings=mappings)

    base_x_str, base_y_str, base_z_str, base_roll_str, base_pitch_str, base_yaw_str = [
        launch_value(context, value, name, profile_values)
        for value, name in zip(
            base_mount_values,
            ("base_x", "base_y", "base_z", "base_roll", "base_pitch", "base_yaw"),
        )
    ]
    base_xyz = [float(base_x_str), float(base_y_str), float(base_z_str)]
    base_rpy = [float(base_roll_str), float(
        base_pitch_str), float(base_yaw_str)]

    if any(abs(value) > 1e-12 for value in base_xyz + base_rpy):
        base_link_names = {f"openarm_{arm_prefix_str}base_link"}
        base_link_names.add(f"openarm_{arm_prefix_str}link0")
        for joint in doc.getElementsByTagName("joint"):
            parent_nodes = joint.getElementsByTagName("parent")
            child_nodes = joint.getElementsByTagName("child")
            if not parent_nodes or not child_nodes:
                continue
            parent_link = parent_nodes[0].getAttribute("link")
            child_link = child_nodes[0].getAttribute("link")
            if parent_link != "world" or child_link not in base_link_names:
                continue

            origin_nodes = joint.getElementsByTagName("origin")
            if origin_nodes:
                origin_node = origin_nodes[0]
            else:
                origin_node = doc.createElement("origin")
                joint.insertBefore(origin_node, parent_nodes[0])

            origin_node.setAttribute(
                "xyz", f"{base_xyz[0]} {base_xyz[1]} {base_xyz[2]}")
            origin_node.setAttribute(
                "rpy", f"{base_rpy[0]} {base_rpy[1]} {base_rpy[2]}")
            break

    return doc.toprettyxml(indent="  ")


def robot_nodes_spawner(
    context: LaunchContext,
    profile,
    description_package,
    arm_type,
    use_fake_hardware,
    runtime_config_package,
    controllers_file,
    can_interface,
    motor_protocol,
    hand,
    can_fd,
    return_to_zero_on_activate,
    enable_motor_output,
    robot_preset,
    arm_prefix,
    kp_values,
    kd_values,
    joint_send_can_ids,
    joint_recv_can_ids,
    gripper_send_can_id,
    gripper_recv_can_id,
    joint_enable_outputs,
    base_mount_values,
):
    profile_values = load_hardware_profile(context, profile)
    robot_description = generate_robot_description(
        context,
        profile,
        description_package,
        arm_type,
        use_fake_hardware,
        can_interface,
        motor_protocol,
        hand,
        can_fd,
        return_to_zero_on_activate,
        enable_motor_output,
        robot_preset,
        arm_prefix,
        kp_values,
        kd_values,
        joint_send_can_ids,
        joint_recv_can_ids,
        gripper_send_can_id,
        gripper_recv_can_id,
        joint_enable_outputs,
        base_mount_values,
    )

    runtime_config_package_str = launch_value(
        context, runtime_config_package, "runtime_config_package", profile_values
    )
    controllers_file_str = launch_value(
        context, controllers_file, "controllers_file", profile_values)
    if not os.path.isabs(controllers_file_str):
        controllers_file_str = os.path.join(
            get_package_share_directory(runtime_config_package_str),
            "config",
            "controllers",
            controllers_file_str,
        )
    robot_description_param = {"robot_description": robot_description}

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description_param],
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="both",
        parameters=[robot_description_param, controllers_file_str],
    )

    return [robot_state_pub_node, control_node]


def controller_spawner(context: LaunchContext, robot_controller, profile):
    profile_values = load_hardware_profile(context, profile)
    robot_controller_str = launch_value(
        context, robot_controller, "robot_controller", profile_values)
    if robot_controller_str not in {
        "forward_position_controller",
        "joint_trajectory_controller",
    }:
        raise ValueError(f"Unknown robot_controller: {robot_controller_str}")

    return [
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[robot_controller_str, "-c", "/controller_manager"],
        )
    ]


def gripper_controller_spawner(context: LaunchContext, hand, profile):
    profile_values = load_hardware_profile(context, profile)
    hand_str = launch_value(context, hand, "hand",
                            profile_values).strip().lower()
    if hand_str != "true":
        return []

    return [
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["gripper_controller", "-c", "/controller_manager"],
        )
    ]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "profile",
            default_value="",
            description="Optional hardware profile YAML under openarm_bringup/config/hardware_profiles, without extension.",
        ),
        DeclareLaunchArgument(
            "description_package",
            default_value="openarm_description",
            description="Description package with robot URDF/xacro files.",
        ),
        DeclareLaunchArgument(
            "arm_type",
            default_value="openarm_v2.0",
            description="Arm type. Accepts: v1.0, v10, openarm_v1.0, v2.0, v20, openarm_v2.0, etc.",
        ),
        DeclareLaunchArgument(
            "robot_preset",
            default_value="right_arm",
            description="Single-arm robot preset for v2.0, e.g. right_arm or left_arm.",
        ),
        DeclareLaunchArgument(
            "use_fake_hardware",
            default_value="true",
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
            default_value="openarm_bringup",
            description="Package with controller configuration files.",
        ),
        DeclareLaunchArgument(
            "controllers_file",
            default_value="openarm_right_arm_hexmovr_controllers.yaml",
            description="Controllers file to use.",
        ),
        DeclareLaunchArgument(
            "can_interface",
            default_value="can0",
            description="CAN interface to use for the arm.",
        ),
        DeclareLaunchArgument(
            "motor_protocol",
            default_value="hexmovr",
            description="Motor protocol to use: damiao or hexmovr.",
        ),
        DeclareLaunchArgument(
            "hand",
            default_value="true",
            description="Whether to include the gripper hardware and finger joints.",
        ),
        DeclareLaunchArgument(
            "can_fd",
            default_value="false",
            description="Whether to enable CAN-FD on the hardware path.",
        ),
        DeclareLaunchArgument(
            "return_to_zero_on_activate",
            default_value="false",
            description="Whether to automatically move to zero during activation.",
        ),
        DeclareLaunchArgument(
            "enable_motor_output",
            default_value="false",
            description="Whether the hardware interface should actively send motor commands. For HexMovr keep this false until joint directions and zeroes are validated.",
        ),
        DeclareLaunchArgument(
            "arm_prefix",
            default_value="right_",
            description="Joint name prefix for the single arm, e.g. right_ or left_.",
        ),
        DeclareLaunchArgument(
            "single_arm_with_body",
            default_value="false",
            description="For v10 single-arm descriptions, include the body/pillar model and mount the arm on it.",
        ),
        DeclareLaunchArgument(
            "single_arm_with_body_and_right_arm",
            default_value="false",
            description="For v10, keep a single controlled left arm while showing the pillar and passive right arm model.",
        ),
        DeclareLaunchArgument(
            "kp1",
            default_value="",
            description="Optional override for joint 1 MIT Kp. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kp2",
            default_value="",
            description="Optional override for joint 2 MIT Kp. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kp3",
            default_value="",
            description="Optional override for joint 3 MIT Kp. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kp4",
            default_value="",
            description="Optional override for joint 4 MIT Kp. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kp5",
            default_value="",
            description="Optional override for joint 5 MIT Kp. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kp6",
            default_value="",
            description="Optional override for joint 6 MIT Kp. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kp7",
            default_value="",
            description="Optional override for joint 7 MIT Kp. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kd1",
            default_value="",
            description="Optional override for joint 1 MIT Kd. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kd2",
            default_value="",
            description="Optional override for joint 2 MIT Kd. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kd3",
            default_value="",
            description="Optional override for joint 3 MIT Kd. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kd4",
            default_value="",
            description="Optional override for joint 4 MIT Kd. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kd5",
            default_value="",
            description="Optional override for joint 5 MIT Kd. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kd6",
            default_value="",
            description="Optional override for joint 6 MIT Kd. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "kd7",
            default_value="",
            description="Optional override for joint 7 MIT Kd. Leave empty to use the description defaults.",
        ),
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="true",
            description="Whether to launch RViz.",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value="arm_only.rviz",
            description="RViz config file under <description_package>/rviz/ to launch.",
        ),
        DeclareLaunchArgument(
            "base_x",
            default_value="0.0",
            description="World-to-base x offset for visualization/model mounting.",
        ),
        DeclareLaunchArgument(
            "base_y",
            default_value="0.0",
            description="World-to-base y offset for visualization/model mounting.",
        ),
        DeclareLaunchArgument(
            "base_z",
            default_value="0.0",
            description="World-to-base z offset for visualization/model mounting.",
        ),
        DeclareLaunchArgument(
            "base_roll",
            default_value="0.0",
            description="World-to-base roll for visualization/model mounting.",
        ),
        DeclareLaunchArgument(
            "base_pitch",
            default_value="0.0",
            description="World-to-base pitch for visualization/model mounting.",
        ),
        DeclareLaunchArgument(
            "base_yaw",
            default_value="0.0",
            description="World-to-base yaw for visualization/model mounting.",
        ),
        DeclareLaunchArgument(
            "joint1_send_can_id",
            default_value="",
            description="Optional HexMovr joint 1 send CAN ID override, e.g. 0x01.",
        ),
        DeclareLaunchArgument(
            "joint2_send_can_id",
            default_value="",
            description="Optional HexMovr joint 2 send CAN ID override, e.g. 0x01.",
        ),
        DeclareLaunchArgument(
            "joint3_send_can_id",
            default_value="",
            description="Optional HexMovr joint 3 send CAN ID override, e.g. 0x01.",
        ),
        DeclareLaunchArgument(
            "joint4_send_can_id",
            default_value="",
            description="Optional HexMovr joint 4 send CAN ID override, e.g. 0x01.",
        ),
        DeclareLaunchArgument(
            "joint5_send_can_id",
            default_value="",
            description="Optional HexMovr joint 5 send CAN ID override, e.g. 0x01.",
        ),
        DeclareLaunchArgument(
            "joint6_send_can_id",
            default_value="",
            description="Optional HexMovr joint 6 send CAN ID override, e.g. 0x01.",
        ),
        DeclareLaunchArgument(
            "joint7_send_can_id",
            default_value="",
            description="Optional HexMovr joint 7 send CAN ID override, e.g. 0x01.",
        ),
        DeclareLaunchArgument(
            "joint1_recv_can_id",
            default_value="",
            description="Optional HexMovr joint 1 receive CAN ID override, e.g. 0x01.",
        ),
        DeclareLaunchArgument(
            "joint2_recv_can_id",
            default_value="",
            description="Optional HexMovr joint 2 receive CAN ID override, e.g. 0x01.",
        ),
        DeclareLaunchArgument(
            "joint3_recv_can_id",
            default_value="",
            description="Optional HexMovr joint 3 receive CAN ID override, e.g. 0x01.",
        ),
        DeclareLaunchArgument(
            "joint4_recv_can_id",
            default_value="",
            description="Optional HexMovr joint 4 receive CAN ID override, e.g. 0x01.",
        ),
        DeclareLaunchArgument(
            "joint5_recv_can_id",
            default_value="",
            description="Optional HexMovr joint 5 receive CAN ID override, e.g. 0x01.",
        ),
        DeclareLaunchArgument(
            "joint6_recv_can_id",
            default_value="",
            description="Optional HexMovr joint 6 receive CAN ID override, e.g. 0x01.",
        ),
        DeclareLaunchArgument(
            "joint7_recv_can_id",
            default_value="",
            description="Optional HexMovr joint 7 receive CAN ID override, e.g. 0x01.",
        ),
        DeclareLaunchArgument(
            "gripper_send_can_id",
            default_value="",
            description="Optional HexMovr gripper send CAN ID override, e.g. 0x08.",
        ),
        DeclareLaunchArgument(
            "gripper_recv_can_id",
            default_value="",
            description="Optional HexMovr gripper receive CAN ID override, e.g. 0x08.",
        ),
        DeclareLaunchArgument(
            "joint1_enable_output",
            default_value="true",
            description="Enable motor output for joint 1.",
        ),
        DeclareLaunchArgument(
            "joint2_enable_output",
            default_value="true",
            description="Enable motor output for joint 2.",
        ),
        DeclareLaunchArgument(
            "joint3_enable_output",
            default_value="true",
            description="Enable motor output for joint 3.",
        ),
        DeclareLaunchArgument(
            "joint4_enable_output",
            default_value="true",
            description="Enable motor output for joint 4.",
        ),
        DeclareLaunchArgument(
            "joint5_enable_output",
            default_value="true",
            description="Enable motor output for joint 5.",
        ),
        DeclareLaunchArgument(
            "joint6_enable_output",
            default_value="true",
            description="Enable motor output for joint 6.",
        ),
        DeclareLaunchArgument(
            "joint7_enable_output",
            default_value="true",
            description="Enable motor output for joint 7.",
        ),
    ]

    profile = LaunchConfiguration("profile")
    description_package = LaunchConfiguration("description_package")
    arm_type = LaunchConfiguration("arm_type")
    robot_preset = LaunchConfiguration("robot_preset")
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")
    robot_controller = LaunchConfiguration("robot_controller")
    runtime_config_package = LaunchConfiguration("runtime_config_package")
    controllers_file = LaunchConfiguration("controllers_file")
    can_interface = LaunchConfiguration("can_interface")
    motor_protocol = LaunchConfiguration("motor_protocol")
    hand = LaunchConfiguration("hand")
    can_fd = LaunchConfiguration("can_fd")
    return_to_zero_on_activate = LaunchConfiguration(
        "return_to_zero_on_activate"
    )
    enable_motor_output = LaunchConfiguration("enable_motor_output")
    arm_prefix = LaunchConfiguration("arm_prefix")
    single_arm_with_body = LaunchConfiguration("single_arm_with_body")
    kp_values = [LaunchConfiguration(f"kp{i}") for i in range(1, 8)]
    kd_values = [LaunchConfiguration(f"kd{i}") for i in range(1, 8)]
    joint_send_can_ids = [LaunchConfiguration(
        f"joint{i}_send_can_id") for i in range(1, 8)]
    joint_recv_can_ids = [LaunchConfiguration(
        f"joint{i}_recv_can_id") for i in range(1, 8)]
    gripper_send_can_id = LaunchConfiguration("gripper_send_can_id")
    gripper_recv_can_id = LaunchConfiguration("gripper_recv_can_id")
    joint_enable_outputs = [LaunchConfiguration(
        f"joint{i}_enable_output") for i in range(1, 8)]
    base_mount_values = [
        LaunchConfiguration("base_x"),
        LaunchConfiguration("base_y"),
        LaunchConfiguration("base_z"),
        LaunchConfiguration("base_roll"),
        LaunchConfiguration("base_pitch"),
        LaunchConfiguration("base_yaw"),
    ]
    launch_rviz = LaunchConfiguration("launch_rviz")
    rviz_config = LaunchConfiguration("rviz_config")

    robot_nodes_spawner_func = OpaqueFunction(
        function=robot_nodes_spawner,
        args=[
            profile, description_package, arm_type, use_fake_hardware,
            runtime_config_package, controllers_file,
            can_interface, motor_protocol, hand, can_fd,
            return_to_zero_on_activate, enable_motor_output, robot_preset, arm_prefix,
            kp_values, kd_values,
            joint_send_can_ids, joint_recv_can_ids, gripper_send_can_id, gripper_recv_can_id,
            joint_enable_outputs, base_mount_values,
        ],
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

    def rviz_spawner(context: LaunchContext):
        profile_values = load_hardware_profile(context, profile)
        if launch_value(context, launch_rviz, "launch_rviz", profile_values).strip().lower() != "true":
            return []
        description_package_str = launch_value(
            context, description_package, "description_package", profile_values
        )
        rviz_config_str = launch_value(
            context, rviz_config, "rviz_config", profile_values)
        rviz_config_file = os.path.join(
            get_package_share_directory(
                description_package_str), "rviz", rviz_config_str
        )
        return [ExecuteProcess(
            cmd=[
                "env", "-i",
                f"HOME={os.environ.get('HOME', '')}",
                f"USER={os.environ.get('USER', '')}",
                f"SHELL={os.environ.get('SHELL', '/bin/bash')}",
                f"DISPLAY={os.environ.get('DISPLAY', '')}",
                f"XAUTHORITY={os.environ.get('XAUTHORITY', '')}",
                f"XDG_RUNTIME_DIR={rviz_runtime_dir}",
                f"PATH={cleaned_path}",
                f"ROS_DISTRO={os.environ.get('ROS_DISTRO', 'humble')}",
                f"ROS_VERSION={os.environ.get('ROS_VERSION', '2')}",
                f"ROS_PYTHON_VERSION={os.environ.get('ROS_PYTHON_VERSION', '3')}",
                f"AMENT_PREFIX_PATH={cleaned_ament_prefix}",
                f"COLCON_PREFIX_PATH={cleaned_colcon_prefix}",
                f"CMAKE_PREFIX_PATH={cleaned_cmake_prefix}",
                f"PYTHONPATH={cleaned_pythonpath}",
                f"LD_LIBRARY_PATH={cleaned_ld_library_path}",
                f"QT_PLUGIN_PATH={cleaned_qt_plugin_path}",
                "rviz2", "-d", rviz_config_file,
            ],
            output="log",
        )]

    rviz_node = OpaqueFunction(function=rviz_spawner)

    joint_state_broadcaster_spawner = OpaqueFunction(
        function=lambda context: [Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster",
                       "--controller-manager", "/controller_manager"],
        )]
    )

    controller_spawner_func = OpaqueFunction(
        function=controller_spawner,
        args=[robot_controller, profile],
    )

    gripper_controller_spawner_func = OpaqueFunction(
        function=gripper_controller_spawner,
        args=[hand, profile],
    )

    launch_delay_seconds = 1.0

    return LaunchDescription(
        declared_arguments + [
            robot_nodes_spawner_func,
            rviz_node,
            TimerAction(period=launch_delay_seconds, actions=[
                        joint_state_broadcaster_spawner]),
            TimerAction(period=launch_delay_seconds,
                        actions=[controller_spawner_func]),
            TimerAction(period=launch_delay_seconds, actions=[
                        gripper_controller_spawner_func]),
        ]
    )
