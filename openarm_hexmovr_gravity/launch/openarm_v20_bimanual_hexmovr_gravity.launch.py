#!/usr/bin/env python3
"""V2 bimanual HexMovr MoveIt launch with gravity compensation enabled.

This is an isolated product-test/development entry point.  It delegates the
hardware description, explicit SocketCAN interface selection and MoveIt composition
to ``openarm_hexmovr_dev`` while forcing gravity compensation on for both arms.
The standard ``hexmovr_demo.launch.py`` defaults remain unchanged.
"""

from __future__ import annotations

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    dev_share = get_package_share_directory("openarm_hexmovr_dev")
    dev_launch = PythonLaunchDescriptionSource(
        f"{dev_share}/launch/openarm_v20_bimanual_hexmovr_dev.launch.py"
    )

    include_arguments = {
        "left_can_interface": LaunchConfiguration("left_can_interface"),
        "right_can_interface": LaunchConfiguration("right_can_interface"),
        "enable_motor_output": LaunchConfiguration("enable_motor_output"),
        "left_enable_motor_output": LaunchConfiguration("left_enable_motor_output"),
        "right_enable_motor_output": LaunchConfiguration("right_enable_motor_output"),
        "return_to_zero_on_activate": LaunchConfiguration(
            "return_to_zero_on_activate"
        ),
        "trajectory_execution_allowed_start_tolerance": LaunchConfiguration(
            "trajectory_execution_allowed_start_tolerance"
        ),
        "hand": LaunchConfiguration("hand"),
        "free_mode": LaunchConfiguration("free_mode"),
        "mirror_mode": "false",
        "gravity_compensation_enabled": "true",
        "gravity_compensation_free_mode": LaunchConfiguration("free_mode"),
        "gravity_compensation_scale": LaunchConfiguration(
            "gravity_compensation_scale"
        ),
        "gravity_compensation_joint_scales": LaunchConfiguration(
            "gravity_compensation_joint_scales"
        ),
        "gravity_compensation_torque_limit_nm": LaunchConfiguration(
            "gravity_compensation_torque_limit_nm"
        ),
        "left_gravity_compensation_enabled": "true",
        "right_gravity_compensation_enabled": "true",
        "left_gravity_compensation_free_mode": LaunchConfiguration("free_mode"),
        "right_gravity_compensation_free_mode": LaunchConfiguration("free_mode"),
        "left_gravity_compensation_scale": LaunchConfiguration(
            "left_gravity_compensation_scale"
        ),
        "right_gravity_compensation_scale": LaunchConfiguration(
            "right_gravity_compensation_scale"
        ),
        "left_gravity_compensation_joint_scales": LaunchConfiguration(
            "gravity_compensation_joint_scales"
        ),
        "right_gravity_compensation_joint_scales": LaunchConfiguration(
            "gravity_compensation_joint_scales"
        ),
        "left_gravity_compensation_torque_limit_nm": LaunchConfiguration(
            "gravity_compensation_torque_limit_nm"
        ),
        "right_gravity_compensation_torque_limit_nm": LaunchConfiguration(
            "gravity_compensation_torque_limit_nm"
        ),
    }

    return LaunchDescription([
        DeclareLaunchArgument("left_can_interface", default_value="can0"),
        DeclareLaunchArgument("right_can_interface", default_value="can1"),
        DeclareLaunchArgument(
            "enable_motor_output",
            default_value="false",
            description="Enable both arm motor outputs; keep false for dry startup.",
        ),
        DeclareLaunchArgument("left_enable_motor_output", default_value=""),
        DeclareLaunchArgument("right_enable_motor_output", default_value=""),
        DeclareLaunchArgument("return_to_zero_on_activate",
                              default_value="false"),
        DeclareLaunchArgument(
            "trajectory_execution_allowed_start_tolerance", default_value="0.10",
            description=(
                "Allow the known V2 model/product zero offset at trajectory start."
            ),
        ),
        DeclareLaunchArgument("hand", default_value="true"),
        DeclareLaunchArgument(
            "free_mode",
            default_value="false",
            description=(
                "Enable gravity-compensated drag mode. In this mode MoveIt and "
                "trajectory controllers are not started."
            ),
        ),
        DeclareLaunchArgument(
            "gravity_compensation_scale", default_value="0.45"),
        DeclareLaunchArgument(
            "gravity_compensation_joint_scales",
            default_value="1.5,1.5,1.1,1.3,1.3,0.75,0.8",
        ),
        DeclareLaunchArgument(
            "gravity_compensation_torque_limit_nm", default_value="1.0"
        ),
        DeclareLaunchArgument(
            "left_gravity_compensation_scale", default_value="0.40"
        ),
        DeclareLaunchArgument(
            "right_gravity_compensation_scale", default_value="0.45"
        ),
        IncludeLaunchDescription(
            dev_launch,
            launch_arguments=include_arguments.items(),
        ),
    ])
