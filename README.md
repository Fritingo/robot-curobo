# robot-curobo

NVIDIA cuRobo v2 GPU-accelerated motion planning inside **rootless Podman (`mig-podman`)** for `Fritingo/robot-infra` **v3.0.0** Pods (fixed `dev` UID `1000`, B3 + NAS 7-mount layout with dual-mode Podman storage [`robot-local-path` local NVMe PVC default vs optional legacy B3 `emptyDir`], Air-Gap `robot-registries-conf`), with persistent Warp/cuRobo JIT caching (`~/.local/curobo_cache/{warp,curobo}`), ROS 2 Jazzy FastDDS `127.0.0.1` UDPv4-only bridging, and Isaac Sim 6.2 SSOT integration.

## 3-Repo Ecosystem Compatibility Matrix & Air-Gap Docker Images

| Repository | Version | Container / Bundle Images | Key v3.0 Alignment |
| :--- | :---: | :--- | :--- |
| **`robot-infra`** | **v3.0.0** | Core: `registry.internal:5000/robot-infra/workspace:3.0.0` (`fritingo/robot-infra:v3.0.0`, `:minimal`, `:latest`); PVC-mode only: `rancher/local-path-provisioner:v0.0.39` (`fritingo/robot-infra:local-path-provisioner-v0.0.39`) + `library/busybox:1.38-musl` (`fritingo/robot-infra:busybox-1.38-musl`, not needed in `--containers-mode emptyDir`) | Fixed `dev` (UID `1000`), dual-mode `containers` storage (`robot-local-path` NVMe PVC default / legacy `emptyDir`), Air-Gap `robot-registries-conf`, HTTP-only Selkies X11 + WebRTC `status.hostIP`, DCGM `DCGM_FI_DEV_*` |
| **`robot-skill`** | **v3.3.0** | Offline Skill Bundle (`busybox:1.38-musl`): `fritingo/robot-skill:v3`, `:v3.3.0`, `:latest` | `robot-infra` plugin (`3.3.0`), `validate_isaac_ros.py --strict`, dual-mode Podman storage preflight & Air-Gap workflows |
| **`robot-curobo`** | **v1.2.0** | Offline Skill Bundle (`busybox:1.38-musl`, NOT runtime): `fritingo/robot-curobo:v1`, `:v1.2.0`, `:latest`<br>Inner Runtime Image (`Dockerfile.curobo`, base `ros:jazzy-ros-base`): `localhost/robot-curobo:v2-jazzy` (`registry.internal:5000/robot-curobo:v2-jazzy`) | `robot-curobo` plugin (`1.2.0`), image persists across Pod restarts in default `robot-local-path` PVC mode, persistent NAS JIT cache (`~/.local/curobo_cache/{warp,curobo}` since `~/.cache` remains ephemeral `10Gi` `emptyDir`), FastDDS SHM boundary guard |

> See `robot-infra/doc/from-zero-deployment-guide.md` for the complete Air-Gap Docker Images inventory (including optional `rdp-router:3.0.0` / `fritingo/robot-infra:rdp-router-3.0.0` single-entrypoint RDP proxy, smoke images `ubuntu:24.04`, `busybox:1.38-musl`, `ros:jazzy-ros-base`, and build-time bases `node:22-slim`, `golang:1.26.12-bookworm`, `ubuntu:24.04`, `busybox:1.38-musl`).

## Structure
- `plugins/robot-curobo/` — Antigravity plugin (`robot-curobo` v1.2.0), rules (`rules/AGENTS.md`), and `curobo-podman-motion` skill.
- `docker/` — Air-gap-ready `Dockerfile.curobo` (`BASE_IMAGE` / `PIP_INDEX_URL` build args, single-UID `APT::Sandbox::User "root";`) and multi-arch `entrypoint_curobo.sh`.
- `examples/e2e_custom_arm_curobo/` — SSOT robot config generator, persistent `curobo_planner_server.py`, ROS 2 Jazzy closed-loop demo, Isaac Sim 6.2 bridge, and `run_e2e_curobo.sh`.
- `install.sh` — Install skill to Antigravity, Claude, Codex, or merge into `robot-skill`.
- `scripts/merge_into_robot_skill.sh` — Idempotent merge into `robot-skill/plugins/robot-infra/skills/`.
- `tests/test_curobo_skill.py` — Stdlib `unittest` suite.
- `doc/architecture-fixes-and-decisions.md` — Architecture fixes, v3.0 B3 + NAS storage & FastDDS boundary decisions, single-UID 5-tier remediation, and MoveIt 2 Jazzy decoupled design.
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
