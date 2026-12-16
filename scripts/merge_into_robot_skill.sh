#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
SKILL_SRC="${REPO_ROOT}/plugins/robot-curobo/skills/curobo-podman-motion"

TARGET_DIR=""
UPDATE_ORCHESTRATOR=0
DRY_RUN=0

usage() {
  cat <<'EOF'
Usage: merge_into_robot_skill.sh --target-dir <robot-skill/plugins/robot-infra> [--update-orchestrator] [--dry-run]
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --target-dir)
      TARGET_DIR="${2:?missing --target-dir value}"
      shift 2
      ;;
    --update-orchestrator)
      UPDATE_ORCHESTRATOR=1
      shift
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if [[ -z "${TARGET_DIR}" ]]; then
  echo "ERROR: --target-dir is required" >&2
  usage >&2
  exit 2
fi

DEST_SKILLS="${TARGET_DIR}/skills"
DEST_SKILL="${DEST_SKILLS}/curobo-podman-motion"

if [[ "${DRY_RUN}" -eq 1 ]]; then
  echo "[dry-run] mkdir -p ${DEST_SKILLS}"
  echo "[dry-run] rm -rf ${DEST_SKILL} && cp -a ${SKILL_SRC} ${DEST_SKILL}"
  if [[ "${UPDATE_ORCHESTRATOR}" -eq 1 ]]; then
    echo "[dry-run] Would ensure curobo-podman-motion is noted in orchestrator if present"
  fi
  exit 0
fi

mkdir -p "${DEST_SKILLS}"
rm -rf "${DEST_SKILL}"
cp -a "${SKILL_SRC}" "${DEST_SKILL}"

echo "Merged curobo-podman-motion into ${DEST_SKILL}"
