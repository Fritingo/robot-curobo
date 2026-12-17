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
export TRITON_LIBCUDA_PATH="${TRITON_LIBCUDA_PATH:-/usr/lib/x86_64-linux-gnu}"
export LD_LIBRARY_PATH="/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"

exec "$@"
