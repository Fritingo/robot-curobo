# `robot-curobo` Plugin

NVIDIA cuRobo v2 GPU-accelerated motion planning inside rootless Podman (`mig-podman`) for `Fritingo/robot-infra` minimal Pods.

## Contents
- `rules/AGENTS.md` — Rootless Podman isolation, FastDDS `127.0.0.1` UDPv4-only, cuRobo v2 API (`MotionPlanner`, `warmup()`, `wxyz` quaternions), SSOT, and L0–L6 gate.
- `skills/curobo-podman-motion/` — Complete skill, architecture/integration/troubleshooting references, preflight/ctl/validator CLIs, and SSOT demo.

## Quick Validation
```bash
python3 "${ROBOT_SKILL_DIR:-../robot-skill}/plugins/robot-infra/skills/robot-infra-orchestrator/scripts/validate_isaac_ros.py" \
  --plugin-dir plugins/robot-curobo --strict
```
