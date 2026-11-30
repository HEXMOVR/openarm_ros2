#!/usr/bin/env bash
set -euo pipefail

cd /root/openarm_ros2/openarm_can

echo '[C++] building openarm_can from the local customer source'
cmake -S . -B build-validation \
  -DCMAKE_BUILD_TYPE=Release \
  -DOPENARM_CAN_BUILD_CLI=OFF \
  -DCMAKE_INSTALL_PREFIX=/opt/openarm-can
cmake --build build-validation -j"$(nproc)"
cmake --install build-validation

echo '[C++] building an external consumer against that installed library'
cmake -S /opt/openarm_validation/cpp_consumer \
  -B /tmp/openarm_can_cpp_consumer-build \
  -DOpenArmCAN_DIR="$(dirname "$(find /opt/openarm-can -name OpenArmCANConfig.cmake -print -quit)")"
cmake --build /tmp/openarm_can_cpp_consumer-build -j"$(nproc)"
/tmp/openarm_can_cpp_consumer-build/openarm_can_cpp_smoke

echo '[C++] validation passed'
