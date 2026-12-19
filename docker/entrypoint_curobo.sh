#!/usr/bin/env bash
set -euo pipefail

if [ -f "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" ]; then
  set +u
  # shellcheck disable=SC1090
  source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
  set -u
fi

# Refresh linker cache for mig-podman bind-mounted libcuda.so.1 so Triton/torch._dynamo finds it
ldconfig 2>/dev/null || true
MULTIARCH_LIB_DIR=""
if command -v dpkg-architecture >/dev/null 2>&1; then
  MULTIARCH_LIB_DIR="/usr/lib/$(dpkg-architecture -qDEB_HOST_MULTIARCH)"
else
  case "$(uname -m)" in
    aarch64|arm64) MULTIARCH_LIB_DIR="/usr/lib/aarch64-linux-gnu" ;;
    *)             MULTIARCH_LIB_DIR="/usr/lib/x86_64-linux-gnu" ;;
  esac
fi
export TRITON_LIBCUDA_PATH="${TRITON_LIBCUDA_PATH:-${MULTIARCH_LIB_DIR}}"
export LD_LIBRARY_PATH="${MULTIARCH_LIB_DIR}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"

# Enforce 127.0.0.1 UDPv4-only FastDDS when mounted inside mig-podman
if [ -f "/etc/ros/fastdds-localhost.xml" ]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-/etc/ros/fastdds-localhost.xml}"
  export FASTDDS_DEFAULT_PROFILES_FILE="${FASTDDS_DEFAULT_PROFILES_FILE:-/etc/ros/fastdds-localhost.xml}"
fi

exec "$@"
