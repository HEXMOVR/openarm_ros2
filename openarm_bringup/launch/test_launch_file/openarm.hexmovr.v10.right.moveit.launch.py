from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    moveit_launch = PathJoinSubstitution(
        [FindPackageShare("openarm_bringup"), "launch",
         "openarm_moveit.launch.py"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("launch_rviz", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(moveit_launch),
                launch_arguments={
                    "profile": "openarm_v10_right_hexmovr",
                    "launch_rviz": LaunchConfiguration("launch_rviz"),
                }.items(),
            ),
        ]
    )
