#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PLUGIN_SRC="${SCRIPT_DIR}/plugins/robot-curobo"
SKILL_SRC="${PLUGIN_SRC}/skills/curobo-podman-motion"

TARGET="antigravity"
DRY_RUN=0
MERGE_ROBOT_SKILL=""

usage() {
  cat <<'EOF'
Usage: install.sh [--target antigravity|claude|codex|all] [--dry-run] [--merge-robot-skill <dir>]
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --target)
      TARGET="${2:?missing --target value}"
      shift 2
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    --merge-robot-skill)
      MERGE_ROBOT_SKILL="${2:?missing --merge-robot-skill value}"
      shift 2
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

run_cmd() {
  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "[dry-run] $*"
  else
    "$@"
  fi
}

install_to_dir() {
  local dest="$1"
  run_cmd mkdir -p "${dest}"
  run_cmd cp -a "${SKILL_SRC}" "${dest}/"
}

case "${TARGET}" in
  antigravity)
    install_to_dir "${HOME}/.gemini/antigravity/skills"
    ;;
  claude)
    install_to_dir "${HOME}/.claude/skills"
    ;;
  codex)
    install_to_dir "${HOME}/.codex/skills"
    ;;
  all)
    install_to_dir "${HOME}/.gemini/antigravity/skills"
    install_to_dir "${HOME}/.claude/skills"
    install_to_dir "${HOME}/.codex/skills"
    ;;
  *)
    echo "Unsupported --target: ${TARGET}" >&2
    exit 2
    ;;
esac

if [[ -n "${MERGE_ROBOT_SKILL}" ]]; then
  if [[ "${DRY_RUN}" -eq 1 ]]; then
    "${SCRIPT_DIR}/scripts/merge_into_robot_skill.sh" --target-dir "${MERGE_ROBOT_SKILL}" --dry-run
  else
    "${SCRIPT_DIR}/scripts/merge_into_robot_skill.sh" --target-dir "${MERGE_ROBOT_SKILL}"
  fi
fi

echo "install.sh completed (target=${TARGET}, dry_run=${DRY_RUN})"
