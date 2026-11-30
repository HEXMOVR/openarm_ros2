#!/usr/bin/env bash
set -eo pipefail

source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
set -u
cd /root/openarm_ros2

echo '[ROS2] checking package discovery'
colcon list --names-only | tee /tmp/ros2_packages.txt

echo '[ROS2] building the customer ROS2 workspace from source'
colcon build --symlink-install \
  --packages-up-to openarm_hardware openarm_hexmovr_dev openarm_hexmovr_gravity openarm_motion_tools \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DOPENARM_CAN_BUILD_CLI=OFF

set +u
source /root/openarm_ros2/install/local_setup.bash
set -u

echo '[ROS2] checking installed packages and executables'
test -n "$(find /root/openarm_ros2/install -name OpenArmCANConfig.cmake -print -quit)"
ros2 pkg prefix openarm_hardware
ros2 pkg prefix openarm_hexmovr_dev
ros2 pkg prefix openarm_hexmovr_gravity
ros2 run openarm_motion_tools openarm_play_bimanual_motion.py --help >/tmp/openarm_motion_tools_help.txt

echo '[ROS2] validation passed'
