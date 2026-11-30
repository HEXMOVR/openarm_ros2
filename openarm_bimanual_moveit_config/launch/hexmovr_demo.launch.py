# Copyright 2026 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0

"""Bimanual OpenArm MoveIt demo for HexMovr hardware.

This launch file intentionally lives beside, rather than replacing, the
original ``demo.launch.py``.  It starts the HexMovr ros2_control hardware,
the bimanual trajectory controllers, MoveIt, and RViz from one entry point.
Motor output is disabled by default.
"""

import os
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


VALID_ARM_TYPES = {
    "v1.0", "v10", "v1_0", "openarm_v1.0", "openarm_v10", "openarm_v1_0",
    "v2.0", "v20", "v2_0", "openarm_v2.0", "openarm_v20", "openarm_v2_0",
}


def resolve_arm_config(arm_type: str) -> tuple[str, str, str]:
    if arm_type not in VALID_ARM_TYPES:
        raise ValueError(
            f"Invalid arm_type: {arm_type}; use openarm_v1.0 or openarm_v2.0"
        )
    if any(value in arm_type for value in ("1.0", "10", "1_0")):
        return "openarm_v1.0", "openarm_v10.urdf.xacro", "openarm_v1.0"
    return "openarm_v2.0", "openarm_v20.urdf.xacro", "openarm_v2.0"


def add_hexmovr_output_param(
    robot_description: str,
    left_enabled: str,
    right_enabled: str,
    gravity_parameters_by_control: dict[str, dict[str, str]],
) -> str:
    """Add independent output gates to the two hardware descriptions.

    Older installed descriptions pass this parameter for a single arm but
    omit it in the bimanual macro.  Patching the generated XML keeps this
    launch entry point self-contained and leaves the original description
    package untouched.  The independent gates are needed for drag teaching:
    the master arm must be free while the slave arm remains torque enabled.
    """
    root = ET.fromstring(robot_description)
    enabled_by_control = {
        "openarm_left_hardware_interface": left_enabled,
        "openarm_right_hardware_interface": right_enabled,
    }
    for control in root.findall("ros2_control"):
        hardware = control.find("hardware")
        if hardware is None:
            continue
        plugin = hardware.find("plugin")
        if plugin is None or (plugin.text or "").strip() != "openarm_hardware/OpenArmHW":
            continue
        param = hardware.find("param[@name='enable_motor_output']")
        if param is None:
            param = ET.SubElement(hardware, "param", {
                                  "name": "enable_motor_output"})
        param.text = enabled_by_control.get(control.get("name", ""), "false")
        gravity_parameters = gravity_parameters_by_control.get(
            control.get("name", ""), {}
        )
        for name, value in gravity_parameters.items():
            param = hardware.find(f"param[@name='{name}']")
            if param is None:
                param = ET.SubElement(hardware, "param", {"name": name})
            param.text = value
    return ET.tostring(root, encoding="unicode")


def get_arg(context: LaunchContext, name: str) -> str:
    return context.perform_substitution(LaunchConfiguration(name))


def build_robot_description(context: LaunchContext) -> tuple[str, str]:
    description_package = get_arg(context, "description_package")
    arm_type = get_arg(context, "arm_type")
    use_fake_hardware = get_arg(context, "use_fake_hardware")
    right_can_interface = get_arg(context, "right_can_interface")
    left_can_interface = get_arg(context, "left_can_interface")
    motor_protocol = get_arg(context, "motor_protocol")
    hand = get_arg(context, "hand")
    can_fd = get_arg(context, "can_fd")
    return_to_zero = get_arg(context, "return_to_zero_on_activate")
    global_enable_output = get_arg(context, "enable_motor_output")
    left_enable_output = get_arg(context, "left_enable_motor_output")
    right_enable_output = get_arg(context, "right_enable_motor_output")
    # Empty per-arm values preserve the original single switch behavior.
    left_enable_output = left_enable_output or global_enable_output
    right_enable_output = right_enable_output or global_enable_output
    gravity_parameters = {
        "gravity_compensation_enabled": get_arg(
            context, "gravity_compensation_enabled"
        ),
        "gravity_compensation_free_mode": get_arg(
            context, "gravity_compensation_free_mode"
        ),
        "gravity_compensation_joint_scales": get_arg(
            context, "gravity_compensation_joint_scales"
        ),
        "gravity_compensation_joint_torque_limits_nm": get_arg(
            context, "gravity_compensation_joint_torque_limits_nm"
        ),
        "gravity_compensation_scale": get_arg(
            context, "gravity_compensation_scale"
        ),
        "gravity_compensation_torque_limit_nm": get_arg(
            context, "gravity_compensation_torque_limit_nm"
        ),
        "gravity_acceleration": get_arg(context, "gravity_acceleration"),
        "gravity_model_file": get_arg(context, "gravity_model_file"),
        "gravity_base_link": get_arg(context, "gravity_base_link"),
        "gravity_tip_link": get_arg(context, "gravity_tip_link"),
        "gravity_payload_mass_kg": get_arg(context, "gravity_payload_mass_kg"),
        "gravity_payload_com_x": get_arg(context, "gravity_payload_com_x"),
        "gravity_payload_com_y": get_arg(context, "gravity_payload_com_y"),
        "gravity_payload_com_z": get_arg(context, "gravity_payload_com_z"),
    }
    # The global values preserve the original single-profile behavior.  Empty
    # per-arm overrides inherit those values, while non-empty overrides allow
    # a hand-guided master and a position-controlled slave to use different
    # free-mode and gravity tuning parameters.
    gravity_parameters_by_control = {
        "openarm_left_hardware_interface": dict(gravity_parameters),
        "openarm_right_hardware_interface": dict(gravity_parameters),
    }
    for arm, control_name in (
        ("left", "openarm_left_hardware_interface"),
        ("right", "openarm_right_hardware_interface"),
    ):
        for suffix in (
            "enabled",
            "free_mode",
            "joint_scales",
            "joint_torque_limits_nm",
            "scale",
            "torque_limit_nm",
        ):
            override = get_arg(
                context, f"{arm}_gravity_compensation_{suffix}"
            )
            if override:
                gravity_parameters_by_control[control_name][
                    f"gravity_compensation_{suffix}"
                ] = override
    kp_values = [get_arg(context, f"kp{i}") for i in range(1, 8)]
    kd_values = [get_arg(context, f"kd{i}") for i in range(1, 8)]

    folder, filename, config_dir = resolve_arm_config(arm_type)
    xacro_path = os.path.join(
        get_package_share_directory(description_package),
        "assets", "robot", folder, "urdf", filename,
    )
    mappings = {
        "arm_type": arm_type,
        "bimanual": "true",
        "ros2_control": "true",
        "use_fake_hardware": use_fake_hardware,
        "left_can_interface": left_can_interface,
        "right_can_interface": right_can_interface,
        "motor_protocol": motor_protocol,
        "hand": hand,
        "can_fd": can_fd,
        "return_to_zero_on_activate": return_to_zero,
        **{f"kp{i}": value for i, value in enumerate(kp_values, start=1)},
        **{f"kd{i}": value for i, value in enumerate(kd_values, start=1)},
    }
    description = xacro.process_file(
        xacro_path, mappings=mappings).toprettyxml(indent="  ")
    description = add_hexmovr_output_param(
        description,
        left_enable_output,
        right_enable_output,
        gravity_parameters_by_control,
    )
    return description, config_dir


def load_moveit_params(context: LaunchContext, robot_description: str, config_dir: str):
    moveit_package = "openarm_bimanual_moveit_config"
    config = (
        MoveItConfigsBuilder("openarm", package_name=moveit_package)
        .robot_description_semantic(
            file_path=f"config/{config_dir}/openarm_bimanual.srdf"
        )
        .robot_description_kinematics(file_path=f"config/{config_dir}/kinematics.yaml")
        .joint_limits(file_path=f"config/{config_dir}/joint_limits.yaml")
        .trajectory_execution(file_path=f"config/{config_dir}/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .to_moveit_configs()
    )
    params = config.to_dict()
    params["robot_description"] = robot_description
    params["trajectory_execution.allowed_start_tolerance"] = float(
        get_arg(context, "trajectory_execution_allowed_start_tolerance")
    )
    params["publish_robot_description"] = True
    params["publish_robot_description_semantic"] = True
    return params


def spawn_nodes(context: LaunchContext):
    robot_description, config_dir = build_robot_description(context)
    controllers_file = get_arg(context, "controllers_file")
    runtime_package = get_arg(context, "runtime_config_package")
    if not os.path.isabs(controllers_file):
        controllers_file = os.path.join(
            get_package_share_directory(runtime_package),
            "config", "controllers", controllers_file,
        )

    description_param = {"robot_description": robot_description}
    moveit_params = load_moveit_params(context, robot_description, config_dir)
    moveit_package_path = get_package_share_directory(
        "openarm_bimanual_moveit_config")
    rviz_config = os.path.join(
        moveit_package_path, "config", config_dir, "moveit.rviz")

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[description_param],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            output="both",
            parameters=[description_param, controllers_file],
        ),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[moveit_params],
            condition=IfCondition(LaunchConfiguration("launch_move_group")),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
            parameters=[moveit_params],
            condition=IfCondition(LaunchConfiguration("launch_rviz")),
        ),
    ]

    # HexMovr initialization performs several CAN request/response rounds for
    # each arm.  Starting the spawners after only 1.5-2.0 s races hardware
    # configuration and makes the command interfaces appear unavailable.  Give
    # both hardware components time to reach active before claiming interfaces.
    controller_manager = "/controller_manager"
    nodes.append(TimerAction(
        period=6.0,
        actions=[Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster", "-c", controller_manager],
            output="screen",
        )],
    ))
    nodes.append(TimerAction(
        period=8.0,
        actions=[Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "left_joint_trajectory_controller",
                "right_joint_trajectory_controller",
                "-c", controller_manager,
            ],
            output="screen",
            condition=IfCondition(LaunchConfiguration(
                "start_motion_controllers")),
        )],
    ))
    if get_arg(context, "hand").lower() == "true":
        nodes.append(TimerAction(
            period=8.0,
            actions=[Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "left_gripper_controller", "right_gripper_controller",
                    "-c", controller_manager,
                ],
                output="screen",
                condition=IfCondition(LaunchConfiguration(
                    "start_motion_controllers")),
            )],
        ))
    return nodes


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("description_package",
                              default_value="openarm_description"),
        DeclareLaunchArgument("arm_type", default_value="openarm_v2.0"),
        DeclareLaunchArgument("use_fake_hardware", default_value="true"),
        DeclareLaunchArgument("runtime_config_package",
                              default_value="openarm_bringup"),
        DeclareLaunchArgument(
            "controllers_file",
            default_value="openarm_bimanual_hexmovr_controllers.yaml",
        ),
        DeclareLaunchArgument("right_can_interface", default_value="can0"),
        DeclareLaunchArgument("left_can_interface", default_value="can1"),
        DeclareLaunchArgument("motor_protocol", default_value="hexmovr"),
        DeclareLaunchArgument("hand", default_value="true"),
        DeclareLaunchArgument("can_fd", default_value="false"),
        DeclareLaunchArgument("return_to_zero_on_activate",
                              default_value="false"),
        DeclareLaunchArgument(
            "trajectory_execution_allowed_start_tolerance", default_value="0.02"
        ),
        DeclareLaunchArgument("enable_motor_output", default_value="false"),
        DeclareLaunchArgument(
            "start_motion_controllers",
            default_value="true",
            description="Start trajectory and gripper controllers.",
        ),
        DeclareLaunchArgument(
            "launch_move_group",
            default_value="true",
            description="Start MoveIt move_group.",
        ),
        DeclareLaunchArgument(
            "left_enable_motor_output",
            default_value="",
            description=(
                "Enable left-arm motor output independently; empty inherits "
                "enable_motor_output."
            ),
        ),
        DeclareLaunchArgument(
            "right_enable_motor_output",
            default_value="",
            description=(
                "Enable right-arm motor output independently; empty inherits "
                "enable_motor_output."
            ),
        ),
        DeclareLaunchArgument(
            "gravity_compensation_enabled", default_value="false"),
        DeclareLaunchArgument(
            "gravity_compensation_free_mode", default_value="false"
        ),
        DeclareLaunchArgument(
            "gravity_compensation_joint_scales", default_value=""
        ),
        DeclareLaunchArgument(
            "gravity_compensation_joint_torque_limits_nm", default_value=""
        ),
        DeclareLaunchArgument(
            "gravity_compensation_scale", default_value="0.0"),
        DeclareLaunchArgument(
            "gravity_compensation_torque_limit_nm", default_value="0.0"
        ),
        DeclareLaunchArgument(
            "left_gravity_compensation_enabled", default_value="",
            description="Optional left-arm override for gravity compensation enable.",
        ),
        DeclareLaunchArgument(
            "right_gravity_compensation_enabled", default_value="",
            description="Optional right-arm override for gravity compensation enable.",
        ),
        DeclareLaunchArgument(
            "left_gravity_compensation_free_mode", default_value="",
            description="Optional left-arm gravity-only/free-mode override.",
        ),
        DeclareLaunchArgument(
            "right_gravity_compensation_free_mode", default_value="",
            description="Optional right-arm gravity-only/free-mode override.",
        ),
        DeclareLaunchArgument(
            "left_gravity_compensation_scale", default_value="",
            description="Optional left-arm gravity scale override.",
        ),
        DeclareLaunchArgument(
            "right_gravity_compensation_scale", default_value="",
            description="Optional right-arm gravity scale override.",
        ),
        DeclareLaunchArgument(
            "left_gravity_compensation_joint_scales", default_value="",
            description="Optional seven left-arm gravity joint scales.",
        ),
        DeclareLaunchArgument(
            "right_gravity_compensation_joint_scales", default_value="",
            description="Optional seven right-arm gravity joint scales.",
        ),
        DeclareLaunchArgument(
            "left_gravity_compensation_torque_limit_nm", default_value="",
            description="Optional left-arm global gravity torque limit.",
        ),
        DeclareLaunchArgument(
            "right_gravity_compensation_torque_limit_nm", default_value="",
            description="Optional right-arm global gravity torque limit.",
        ),
        DeclareLaunchArgument(
            "left_gravity_compensation_joint_torque_limits_nm", default_value="",
            description="Optional seven left-arm gravity torque limits.",
        ),
        DeclareLaunchArgument(
            "right_gravity_compensation_joint_torque_limits_nm", default_value="",
            description="Optional seven right-arm gravity torque limits.",
        ),
        DeclareLaunchArgument("gravity_acceleration", default_value="9.81"),
        DeclareLaunchArgument("gravity_model_file", default_value=""),
        DeclareLaunchArgument("gravity_base_link", default_value=""),
        DeclareLaunchArgument("gravity_tip_link", default_value=""),
        DeclareLaunchArgument("gravity_payload_mass_kg", default_value="0.0"),
        DeclareLaunchArgument("gravity_payload_com_x", default_value="0.0"),
        DeclareLaunchArgument("gravity_payload_com_y", default_value="0.0"),
        DeclareLaunchArgument("gravity_payload_com_z", default_value="0.0"),
        # Conservative HexMovr MIT gains validated on the current arm.
        DeclareLaunchArgument("kp1", default_value="12.0"),
        DeclareLaunchArgument("kp2", default_value="10.0"),
        DeclareLaunchArgument("kp3", default_value="8.0"),
        DeclareLaunchArgument("kp4", default_value="5.0"),
        DeclareLaunchArgument("kp5", default_value="5.0"),
        DeclareLaunchArgument("kp6", default_value="5.0"),
        DeclareLaunchArgument("kp7", default_value="5.0"),
        DeclareLaunchArgument("kd1", default_value="0.5"),
        DeclareLaunchArgument("kd2", default_value="0.4"),
        DeclareLaunchArgument("kd3", default_value="0.3"),
        DeclareLaunchArgument("kd4", default_value="0.2"),
        DeclareLaunchArgument("kd5", default_value="0.2"),
        DeclareLaunchArgument("kd6", default_value="0.2"),
        DeclareLaunchArgument("kd7", default_value="0.2"),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=spawn_nodes)])
