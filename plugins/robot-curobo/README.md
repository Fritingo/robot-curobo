# `robot-curobo` Plugin (`v1.2.0`)

NVIDIA cuRobo v2 GPU-accelerated motion planning inside rootless Podman (`mig-podman`) for `Fritingo/robot-infra` **v3.0.0** (B3 + NAS, fixed `dev` UID `1000`, Air-Gap) and `robot-skill` **v3.3.0**.

## Contents
- `rules/AGENTS.md` — Rootless Podman isolation, B3 + NAS persistent JIT cache (`~/.local/curobo_cache/{warp,curobo}`), FastDDS `127.0.0.1` UDPv4-only boundary, cuRobo v2 API (`MotionPlanner`, `warmup()`, `wxyz` quaternions), SSOT, and L0–L6 gate.
- `skills/curobo-podman-motion/` — Complete skill, architecture/integration/troubleshooting references, preflight/ctl/validator CLIs, and SSOT demo.

## Quick Validation
```bash
python3 plugins/robot-curobo/skills/curobo-podman-motion/scripts/validate_curobo_skill.py \
  --plugin-dir plugins/robot-curobo --strict
python3 "${ROBOT_SKILL_DIR:-../robot-skill}/plugins/robot-infra/skills/robot-infra-orchestrator/scripts/validate_isaac_ros.py" \
  --plugin-dir plugins/robot-curobo --strict
```
