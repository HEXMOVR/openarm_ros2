#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SOURCE_DIR="${OPENARM_CUSTOMER_SOURCE:-/home/hexmovr02/openarm_docker_test/customer_src/openarm_ros2}"
IMAGE_TAG="${OPENARM_VALIDATION_IMAGE:-openarm-hexmovr-validation:humble}"
CONTEXT_DIR="$(mktemp -d /tmp/openarm-hexmovr-validation-context.XXXXXX)"
trap 'rm -rf "${CONTEXT_DIR}"' EXIT

if [[ ! -d "${SOURCE_DIR}" ]]; then
  echo "Customer source not found: ${SOURCE_DIR}" >&2
  exit 2
fi

cp "${ROOT_DIR}/Dockerfile" "${CONTEXT_DIR}/Dockerfile"
cp "${ROOT_DIR}/entrypoint.sh" "${ROOT_DIR}/validate_ros2.sh" \
  "${ROOT_DIR}/validate_cpp.sh" "${CONTEXT_DIR}/"
cp -a "${ROOT_DIR}/cpp_consumer" "${CONTEXT_DIR}/cpp_consumer"
rsync -a --delete \
  --exclude='.git' \
  --exclude='build' --exclude='build-release' --exclude='build_ws' \
  --exclude='install' --exclude='log' --exclude='__pycache__' \
  "${SOURCE_DIR}/" "${CONTEXT_DIR}/openarm_ros2/"

echo "Building ${IMAGE_TAG} from customer source: ${SOURCE_DIR}"
docker build --pull -t "${IMAGE_TAG}" "${CONTEXT_DIR}"
echo "Image ready: ${IMAGE_TAG}"
