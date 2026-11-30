from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "profile", default_value="openarm_v20_right_hexmovr"
            ),
            DeclareLaunchArgument(
                "config_package", default_value="openarm_bringup"),
            DeclareLaunchArgument("launch_rviz", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("openarm_bringup"),
                            "launch",
                            "openarm_moveit.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "profile": LaunchConfiguration("profile"),
                    "config_package": LaunchConfiguration("config_package"),
                    "launch_rviz": LaunchConfiguration("launch_rviz"),
                    "default_planning_pipeline": "pilz_industrial_motion_planner",
                    "enable_pilz_sequence": "true",
                }.items(),
            ),
        ]
    )
