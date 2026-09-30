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
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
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
                    "arm_type": "openarm_v2.0",
                    "robot_preset": "left_arm",
                    "controllers_file": "openarm_left_arm_hexmovr_controllers.yaml",
                    "can_interface": "can0",
                    "motor_protocol": "hexmovr",
                    "hand": "false",
                    "can_fd": "false",
                    "arm_prefix": "left_",
                    "return_to_zero_on_activate": "false",
                    "enable_motor_output": "false",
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
                }.items(),
            )
        ]
    )
