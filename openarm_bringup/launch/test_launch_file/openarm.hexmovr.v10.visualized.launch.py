from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup_launch = PathJoinSubstitution(
        [FindPackageShare("openarm_bringup"), "launch", "openarm.launch.py"]
    )

    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(bringup_launch),
                launch_arguments={
                    "use_fake_hardware": "false",
                    "arm_type": "v10",
                    "controllers_file": "openarm_v10_hexmovr_controllers.yaml",
                    "can_interface": "can0",
                    "motor_protocol": "hexmovr",
                    "hand": "true",
                    "can_fd": "false",
                    "arm_prefix": "",
                    "single_arm_with_body": "false",
                    "single_arm_with_body_and_right_arm": "true",
                    "base_z": "0.8",
                    "base_roll": "-1.57079632679",
                    "base_pitch": "0",
                    "base_yaw": "0",
                    "return_to_zero_on_activate": "false",
                    "enable_motor_output": "true",
                    "launch_rviz": "true",
                    "rviz_config": "arm_v10.rviz",
                    "joint1_send_can_id": "0x01",
                    "joint1_recv_can_id": "0x01",
                    "kp1": "70",
                    "kd1": "2.75",
                    "joint2_send_can_id": "0x02",
                    "joint2_recv_can_id": "0x02",
                    "kp2": "70.0",
                    "kd2": "2.5",
                    "joint3_send_can_id": "0x03",
                    "joint3_recv_can_id": "0x03",
                    "kp3": "70",
                    "kd3": "2.0",
                    "joint4_send_can_id": "0x04",
                    "joint4_recv_can_id": "0x04",
                    "kp4": "60",
                    "kd4": "2.0",
                    "joint5_send_can_id": "0x05",
                    "joint5_recv_can_id": "0x05",
                    "kp5": "5.0",
                    "kd5": "0.2",
                    "joint6_send_can_id": "0x06",
                    "joint6_recv_can_id": "0x06",
                    "kp6": "5.0",
                    "kd6": "0.2",
                    "joint7_send_can_id": "0x07",
                    "joint7_recv_can_id": "0x07",
                    "kp7": "5.0",
                    "kd7": "0.2",
                    "gripper_send_can_id": "0x08",
                    "gripper_recv_can_id": "0x08",
                    "gripper_sign": "-1",
                    "gripper_command_sign": "-1",
                    "gripper_open_calib": "0.044504778740967865",
                    "gripper_close_calib": "0",
                    "joint1_sign": "-1",
                    "joint2_sign": "-1",
                    "joint3_sign": "-1",
                    "joint4_sign": "-1",
                    "joint5_sign": "-1",
                    "joint6_sign": "-1",
                    "joint7_sign": "-1",
                    "joint1_offset": "0",
                    "joint2_offset": "0",
                    "joint3_offset": "0",
                    "joint4_offset": "0",
                    "joint5_offset": "0",
                    "joint6_offset": "0",
                    "joint7_offset": "0",
                }.items(),
            ),
            Node(
                package="openarm_bringup",
                executable="openarm_publish_fixed_joint_state.py",
                arguments=[
                    "--joint-name", "openarm_right_joint1",
                    "--joint-name", "openarm_right_joint2",
                    "--joint-name", "openarm_right_joint3",
                    "--joint-name", "openarm_right_joint4",
                    "--joint-name", "openarm_right_joint5",
                    "--joint-name", "openarm_right_joint6",
                    "--joint-name", "openarm_right_joint7",
                    "--joint-name", "openarm_right_finger_joint1",
                    "--position", "0.0",
                    "--rate", "10.0",
                ],
                output="screen",
            ),
        ]
    )
