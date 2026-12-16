# robot-curobo

NVIDIA cuRobo v2 GPU-accelerated motion planning inside **rootless Podman (`mig-podman`)** for `Fritingo/robot-infra` minimal Pods, with ROS 2 Jazzy FastDDS `127.0.0.1` UDPv4-only bridging and Isaac Sim 6.2 SSOT integration.

## Structure
- `plugins/robot-curobo/` — Antigravity plugin (`robot-curobo` v1.0.0), rules (`rules/AGENTS.md`), and `curobo-podman-motion` skill.
- `install.sh` — Install skill to Antigravity, Claude, Codex, or merge into `robot-skill`.
- `scripts/merge_into_robot_skill.sh` — Idempotent merge into `robot-skill/plugins/robot-infra/skills/`.
- `tests/test_curobo_skill.py` — Stdlib `unittest` suite.
- `doc/architecture-fixes-and-decisions.md` — Architecture fixes, single-UID 5-tier remediation, and MoveIt 2 Jazzy decoupled design.
- `doc/e2e-curobo-verification-report.md` — End-to-end verification report (L0–L6).

## Quick Start
```bash
# 1. L0 Preflight & Static Validation
python3 plugins/robot-curobo/skills/curobo-podman-motion/scripts/curobo_podman_preflight.py --pretty
python3 plugins/robot-curobo/skills/curobo-podman-motion/scripts/validate_curobo_skill.py \
  --plugin-dir plugins/robot-curobo --strict

# 2. Run Unit Tests
python3 -W error::ResourceWarning -m unittest discover -s tests -v
```
