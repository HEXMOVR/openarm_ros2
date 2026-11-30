FROM osrf/ros:humble-desktop-full

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    ninja-build \
    pkg-config \
    git \
    python3-pip \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-vcstool \
    && rm -rf /var/lib/apt/lists/*

COPY openarm_ros2 /root/openarm_ros2

# Make this a genuine from-scratch validation image. Build/install artefacts
# copied from a developer machine must not affect the result.
RUN find /root/openarm_ros2 -type d \( \
      -name build -o -name build-release -o -name build_ws -o \
      -name install -o -name log -o -name __pycache__ \) \
      -prune -exec rm -rf {} + \
    && rosdep init 2>/dev/null || true

RUN rosdep update \
    && apt-get update \
    && rosdep install --from-paths /root/openarm_ros2 \
       --ignore-src --rosdistro "${ROS_DISTRO}" -r -y \
       --skip-keys "zed_description ros_gz" \
    && rm -rf /var/lib/apt/lists/*

COPY entrypoint.sh validate_ros2.sh validate_cpp.sh /opt/openarm_validation/
COPY cpp_consumer /opt/openarm_validation/cpp_consumer

RUN chmod +x /opt/openarm_validation/*.sh

WORKDIR /root/openarm_ros2
ENTRYPOINT ["/opt/openarm_validation/entrypoint.sh"]
CMD ["bash"]
