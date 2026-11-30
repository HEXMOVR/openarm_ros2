# Copyright 2026 Enactic, Inc.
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

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def _launch_impl(context):
    active_joint = int(context.perform_substitution(
        LaunchConfiguration("active_joint")))
    if active_joint < 1 or active_joint > 7:
        raise ValueError("active_joint must be in [1, 7].")

    bringup_launch = PathJoinSubstitution(
        [FindPackageShare("openarm_bringup"), "launch", "openarm.launch.py"]
    )

    launch_arguments = {
        "use_fake_hardware": "false",
        "arm_type": "openarm_v2.0",
        "robot_preset": "left_arm",
        "controllers_file": "openarm_left_arm_hexmovr_controllers.yaml",
        "can_interface": "can0",
        "motor_protocol": "hexmovr",
        "hand": "false",
        "can_fd": "false",
        "arm_prefix": "left_",
        "return_to_zero_on_activate": "false",
        "enable_motor_output": "true",
        "launch_rviz": "false",
        "joint1_send_can_id": "0x01",
        "joint1_recv_can_id": "0x01",
        "joint2_send_can_id": "0x02",
        "joint2_recv_can_id": "0x02",
        "joint3_send_can_id": "0x03",
        "joint3_recv_can_id": "0x03",
        "joint4_send_can_id": "0x04",
        "joint4_recv_can_id": "0x04",
        "joint5_send_can_id": "0x05",
        "joint5_recv_can_id": "0x05",
        "joint6_send_can_id": "0x06",
        "joint6_recv_can_id": "0x06",
        "joint7_send_can_id": "0x07",
        "joint7_recv_can_id": "0x07",
        "kp1": context.perform_substitution(LaunchConfiguration("kp1")),
        "kp2": context.perform_substitution(LaunchConfiguration("kp2")),
        "kp3": context.perform_substitution(LaunchConfiguration("kp3")),
        "kp4": context.perform_substitution(LaunchConfiguration("kp4")),
        "kp5": context.perform_substitution(LaunchConfiguration("kp5")),
        "kp6": context.perform_substitution(LaunchConfiguration("kp6")),
        "kp7": context.perform_substitution(LaunchConfiguration("kp7")),
        "kd1": context.perform_substitution(LaunchConfiguration("kd1")),
        "kd2": context.perform_substitution(LaunchConfiguration("kd2")),
        "kd3": context.perform_substitution(LaunchConfiguration("kd3")),
        "kd4": context.perform_substitution(LaunchConfiguration("kd4")),
        "kd5": context.perform_substitution(LaunchConfiguration("kd5")),
        "kd6": context.perform_substitution(LaunchConfiguration("kd6")),
        "kd7": context.perform_substitution(LaunchConfiguration("kd7")),
    }

    for i in range(1, 8):
        launch_arguments[f"joint{i}_enable_output"] = "true" if i == active_joint else "false"

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup_launch),
            launch_arguments=launch_arguments.items(),
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "active_joint",
                default_value="6",
                description="Single joint to enable, in [1, 7].",
            ),
            DeclareLaunchArgument("kp1", default_value=""),
            DeclareLaunchArgument("kp2", default_value=""),
            DeclareLaunchArgument("kp3", default_value=""),
            DeclareLaunchArgument("kp4", default_value=""),
            DeclareLaunchArgument("kp5", default_value=""),
            DeclareLaunchArgument("kp6", default_value=""),
            DeclareLaunchArgument("kp7", default_value=""),
            DeclareLaunchArgument("kd1", default_value=""),
            DeclareLaunchArgument("kd2", default_value=""),
            DeclareLaunchArgument("kd3", default_value=""),
            DeclareLaunchArgument("kd4", default_value=""),
            DeclareLaunchArgument("kd5", default_value=""),
            DeclareLaunchArgument("kd6", default_value=""),
            DeclareLaunchArgument("kd7", default_value=""),
            OpaqueFunction(function=_launch_impl),
        ]
    )
