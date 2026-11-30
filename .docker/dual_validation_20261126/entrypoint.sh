#!/usr/bin/env bash
set -eo pipefail

source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
set -u
cd /root/openarm_ros2

case "${1:-bash}" in
  ros2)
    exec /opt/openarm_validation/validate_ros2.sh
    ;;
  cpp)
    exec /opt/openarm_validation/validate_cpp.sh
    ;;
  all)
    /opt/openarm_validation/validate_ros2.sh
    exec /opt/openarm_validation/validate_cpp.sh
    ;;
  bash)
    exec bash
    ;;
  *)
    exec "$@"
    ;;
esac
