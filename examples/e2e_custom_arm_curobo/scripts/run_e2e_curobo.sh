#!/usr/bin/env bash
set -euo pipefail

IMAGE="${CUROBO_IMAGE:-localhost/robot-curobo:v2-jazzy}"
OUT_DIR="${CUROBO_E2E_DIR:-/tmp/curobo_e2e}"
ROBOT_CFG="${OUT_DIR}/custom_arm_curobo.yml"
WARP_CACHE="${HOME}/.cache/robot-curobo/warp"
CUROBO_CACHE="${HOME}/.cache/robot-curobo/curobo"
FASTDDS_PROFILE="${FASTDDS_DEFAULT_PROFILES_FILE:-/etc/ros/fastdds-localhost.xml}"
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

mig-podman run --rm --network=host \
  -e FASTDDS_DEFAULT_PROFILES_FILE="${FASTDDS_PROFILE}" \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e WARP_CACHE_DIR=/root/.cache/warp \
  -e CUROBO_CACHE_DIR=/root/.cache/curobo \
  -e PYTORCH_ALLOC_CONF=expandable_segments:True \
  -v "${FASTDDS_PROFILE}:${FASTDDS_PROFILE}:ro" \
  -v "${WARP_CACHE}:/root/.cache/warp:rw" \
  -v "${CUROBO_CACHE}:/root/.cache/curobo:rw" \
  -v /workspace/robot-infra:/workspace/robot-infra:ro \
  -v /workspace/robot-curobo:/workspace/robot-curobo:rw \
  -v "${OUT_DIR}:${OUT_DIR}:rw" \
  "${IMAGE}" \
  bash -lc "
    python3 /workspace/robot-curobo/examples/e2e_custom_arm_curobo/scripts/build_curobo_robot_cfg.py --out '${ROBOT_CFG}' --verify &&
    python3 /workspace/robot-curobo/examples/e2e_custom_arm_curobo/scripts/curobo_ros2_demo.py --robot-cfg '${ROBOT_CFG}' --mode '${MODE}' ${EXTRA_ARGS}
  "
