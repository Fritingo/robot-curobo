# `robot-curobo` Plugin (`v1.2.0`)

NVIDIA cuRobo v2 GPU-accelerated motion planning inside rootless Podman (`mig-podman`) for `Fritingo/robot-infra` **v3.0.0** (dual-mode Podman storage: default `robot-local-path` local NVMe PVC via `rancher/local-path-provisioner:v0.0.39` + `busybox:1.38-musl` vs optional legacy B3 `emptyDir`; fixed `dev` UID `1000`, Air-Gap) and `robot-skill` **v3.3.0**.

## Contents
- `rules/AGENTS.md` — Rootless Podman isolation, dual-mode container storage (`localhost/robot-curobo:v2-jazzy` survives Pod restarts on the same GPU node in default `robot-local-path` PVC mode vs reload/pull in `emptyDir` mode), persistent NAS JIT cache (`~/.local/curobo_cache/{warp,curobo}`, since `~/.cache` stays ephemeral `10Gi` `emptyDir`), FastDDS `127.0.0.1` UDPv4-only boundary, cuRobo v2 API (`MotionPlanner`, `warmup()`, `wxyz` quaternions), SSOT, and L0–L6 gate.
- `skills/curobo-podman-motion/` — Complete skill, architecture/integration/troubleshooting references (including full Air-Gap Docker Images breakdown separating runtime `localhost/robot-curobo:v2-jazzy` / `registry.internal:5000/robot-curobo:v2-jazzy` from offline skill bundle `fritingo/robot-curobo:v1.2.0`), preflight/ctl/validator CLIs, and SSOT demo.

## Quick Validation
```bash
python3 plugins/robot-curobo/skills/curobo-podman-motion/scripts/validate_curobo_skill.py \
  --plugin-dir plugins/robot-curobo --strict
python3 "${ROBOT_SKILL_DIR:-../robot-skill}/plugins/robot-infra/skills/robot-infra-orchestrator/scripts/validate_isaac_ros.py" \
  --plugin-dir plugins/robot-curobo --strict
```
