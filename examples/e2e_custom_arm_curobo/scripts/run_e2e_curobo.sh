#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
ROBOT_CUROBO_DIR="${ROBOT_CUROBO_DIR:-${REPO_ROOT}}"
if [[ -z "${ROBOT_INFRA_DIR:-}" ]]; then
  if [[ -d "/workspace/robot-infra" ]]; then
    ROBOT_INFRA_DIR="/workspace/robot-infra"
  else
    ROBOT_INFRA_DIR="$(cd "${REPO_ROOT}/../robot-infra" 2>/dev/null && pwd || echo "/workspace/robot-infra")"
  fi
fi

IMAGE="${CUROBO_IMAGE:-localhost/robot-curobo:v2-jazzy}"
OUT_DIR="${CUROBO_E2E_DIR:-/tmp/curobo_e2e}"
ROBOT_CFG="${OUT_DIR}/custom_arm_curobo.yml"
# Under robot-infra v3.0 B3 + NAS, ~/.cache is ephemeral emptyDir (10Gi);
# default JIT caches to persistent NAS path ~/.local/curobo_cache/{warp,curobo}.
CACHE_ROOT="${CUROBO_CACHE_ROOT:-${HOME}/.local/curobo_cache}"
WARP_CACHE="${WARP_CACHE_DIR:-${CACHE_ROOT}/warp}"
CUROBO_CACHE="${CUROBO_CACHE_DIR:-${CACHE_ROOT}/curobo}"
# Always keep outer<->inner mig-podman on 127.0.0.1 UDPv4-only (never leak outer fastdds-shm.xml)
FASTDDS_PROFILE="${CUROBO_FASTDDS_PROFILE:-/etc/ros/fastdds-localhost.xml}"
MODE="closed-loop"
EXTRA_ARGS=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode)
      MODE="$2"
      shift 2
      ;;
    --probe-advanced)
      EXTRA_ARGS="${EXTRA_ARGS} --probe-advanced"
      shift
      ;;
    *)
      shift
      ;;
  esac
done

mkdir -p "${OUT_DIR}" "${WARP_CACHE}" "${CUROBO_CACHE}"

mig-podman run --rm --network=host --security-opt label=disable \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  -e FASTRTPS_DEFAULT_PROFILES_FILE="${FASTDDS_PROFILE}" \
  -e FASTDDS_DEFAULT_PROFILES_FILE="${FASTDDS_PROFILE}" \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e WARP_CACHE_DIR=/root/.cache/warp \
  -e CUROBO_CACHE_DIR=/root/.cache/curobo \
  -e PYTORCH_ALLOC_CONF=expandable_segments:True \
  -v "${FASTDDS_PROFILE}:${FASTDDS_PROFILE}:ro" \
  -v "${WARP_CACHE}:/root/.cache/warp:rw" \
  -v "${CUROBO_CACHE}:/root/.cache/curobo:rw" \
  -v "${ROBOT_INFRA_DIR}:/workspace/robot-infra:ro" \
  -v "${ROBOT_CUROBO_DIR}:/workspace/robot-curobo:rw" \
  -v "${OUT_DIR}:${OUT_DIR}:rw" \
  "${IMAGE}" \
  bash -lc "
    python3 /workspace/robot-curobo/examples/e2e_custom_arm_curobo/scripts/build_curobo_robot_cfg.py --out '${ROBOT_CFG}' --verify &&
    python3 /workspace/robot-curobo/examples/e2e_custom_arm_curobo/scripts/curobo_ros2_demo.py --robot-cfg '${ROBOT_CFG}' --mode '${MODE}' ${EXTRA_ARGS}
  "
