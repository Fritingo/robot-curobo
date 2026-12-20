---
name: curobo-podman-motion
description: >
  Run NVIDIA cuRobo v2 GPU-accelerated motion planning inside rootless Podman
  (mig-podman) within Fritingo/robot-infra v3.0 (B3 + NAS, Air-Gap) Pods, with
  persistent JIT cache, ROS 2 Jazzy FastDDS 127.0.0.1 UDPv4-only bridging, and
  Isaac Sim 6.2 SSOT integration.
  在 robot-infra v3.0 (B3 + NAS) 內以 rootless Podman (mig-podman) 建置與執行
  NVIDIA cuRobo v2 GPU 運動規劃、ROS 2 Jazzy FastDDS 橋接與 Isaac Sim 6.2 SSOT 閉環驗證。
---

# cuRobo v2 in Rootless Podman (`curobo-podman-motion`)

Use this skill when building, validating, or running **NVIDIA cuRobo v2** motion planning inside `Fritingo/robot-infra` **v3.0** Pods (fixed `dev` UID `1000`, B3 + NAS 7-mount layout, Air-Gap `robot-registries-conf`) using **rootless Podman (`mig-podman`)**, **ROS 2 Jazzy**, and **Isaac Sim 6.2**.

## Hard Constraints
1. **Rootless Podman-Only**: Never install cuRobo on the host or outer `robot-infra` Pod. Always use `mig-podman` inside `robot-infra`.
2. **Single-UID `apt-get`**: Every `Dockerfile` built under rootless Podman MUST set `APT::Sandbox::User "root";` before `apt-get update`.
3. **Dual-Mode Podman Storage & Persistent JIT Cache**: Under `robot-infra` v3.0, `~/.local/share/containers` (`60Gi` native `overlay`) defaults to **`robot-local-path` local NVMe PVC** (`localhost/robot-curobo:v2-jazzy` survives Pod restarts on the same GPU node; optional legacy B3 `emptyDir` wipes images on restart; never NFS). However, **`~/.cache` (`10Gi`) is STILL ephemeral `emptyDir`** (wiped on Pod restart), so default Warp/cuRobo JIT caches to persistent NAS `~/.local/curobo_cache/{warp,curobo}` (override via `WARP_CACHE_DIR` / `CUROBO_CACHE_DIR`, or `CUROBO_CACHE_MODE=ephemeral` for local I/O).
4. **FastDDS `127.0.0.1` UDPv4-Only Boundary**: Use `--network=host`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, and BOTH `FASTRTPS_DEFAULT_PROFILES_FILE` and `FASTDDS_DEFAULT_PROFILES_FILE` set to `/etc/ros/fastdds-localhost.xml` (never leak outer `ROS_FASTDDS_PROFILE=shm` into `mig-podman` unless `MIG_PODMAN_SHARE_IPC=1`).
5. **cuRobo v2 API & `wxyz` Quaternions**: Use `curobo.motion_planner.MotionPlanner` + `planner.warmup()`. Never import deprecated v1 `curobo.wrap`. cuRobo v2 `Pose` uses **`wxyz`** (`[qw, qx, qy, qz]`); convert explicitly from/to ROS 2 `geometry_msgs/Pose` (`xyzw`).
6. **SSOT, ROX Mounts & Cleanliness**: Treat `/opt/isaac-assets`, `/opt/robot-skills`, and optional `/opt/isaac-sim` as `:ro` (use `--portable-root "$ISAAC_KIT_PORTABLE_ROOT"`). Zero hardcoded `/home/<user>/...` paths (use `~` / `$HOME`), private IPs, or S3 / Omniverse remote URLs.

## L0–L6 Verification Workflow

| Level | Gate | Command / Action |
| :--- | :--- | :--- |
| **L0** | Static & Preflight | `python3 scripts/curobo_podman_preflight.py --pretty` and `python3 scripts/validate_curobo_skill.py --plugin-dir <plugin> --strict` |
| **L1** | Plugin & Script QA | `validate_isaac_ros.py --plugin-dir <plugin> --strict` |
| **L2** | Container Build & Smoke | `python3 scripts/curobo_podman_ctl.py build` then `smoke` (verifies `nvidia-smi`, `torch.cuda`, `warp`, `MotionPlanner`, FastDDS `127.0.0.1` ping) |
| **L3** | SSOT Robot Config | Generate `<robot>_curobo.yml` from URDF/USD inside `mig-podman` |
| **L4** | MotionPlanner Warmup | Run `planner.warmup()` + collision-free trajectory query |
| **L5–L6** | Isaac Sim 6.2 Closed-Loop | Bridge `curobo_ros2_demo.py` <-> Isaac Sim 6.2 over ROS 2 Jazzy FastDDS `127.0.0.1` |

## Quick Commands
- **Preflight**: `python3 scripts/curobo_podman_preflight.py --pretty`
- **Build (Air-Gap ready)**: `python3 scripts/curobo_podman_ctl.py build --dry-run` (or `--base-image registry.internal:5000/osrf/ros:jazzy-ros-base`)
- **Smoke**: `python3 scripts/curobo_podman_ctl.py smoke --dry-run`
- **Run**: `python3 scripts/curobo_podman_ctl.py run --script examples/curobo_ssot_motion_demo.py --dry-run`
- **Air-Gap Bundle**: `python3 scripts/curobo_podman_ctl.py save-tar --output robot-curobo-v2-jazzy.tar`

## References
- `references/curobo-v2-architecture.md` — cuRoboV2-Fast / cuRoboV2 / cuRobo v1 synthesis, v2 Python API, `wxyz` convention
- `references/podman-robot-infra-integration.md` — `robot-infra` v3.0 B3 + NAS 7-mount layout, persistent JIT cache, `mig-podman` flags, Air-Gap registry, FastDDS boundary, VRAM budgeting
- `references/troubleshooting-and-limits.md` — Rootless Podman, B3 + NAS cache/quota, FastDDS SHM boundary, CUDA/Warp JIT, and VRAM issues
