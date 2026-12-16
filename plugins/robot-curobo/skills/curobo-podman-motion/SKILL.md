---
name: curobo-podman-motion
description: >
  Run NVIDIA cuRobo v2 GPU-accelerated motion planning inside rootless Podman
  (mig-podman) within Fritingo/robot-infra minimal Pods, with ROS 2 Jazzy
  FastDDS 127.0.0.1 UDPv4-only bridging and Isaac Sim 6.2 SSOT integration.
  在 robot-infra 內以 rootless Podman (mig-podman) 建置與執行 NVIDIA cuRobo v2
  GPU 運動規劃、ROS 2 Jazzy FastDDS 橋接與 Isaac Sim 6.2 SSOT 閉環驗證。
---

# cuRobo v2 in Rootless Podman (`curobo-podman-motion`)

Use this skill when building, validating, or running **NVIDIA cuRobo v2** motion planning inside `Fritingo/robot-infra` minimal Pods using **rootless Podman (`mig-podman`)**, **ROS 2 Jazzy**, and **Isaac Sim 6.2**.

## Hard Constraints
1. **Rootless Podman-Only**: Never install cuRobo on the host or outer `robot-infra` Pod. Always use `mig-podman` inside `robot-infra`.
2. **Single-UID `apt-get`**: Every `Dockerfile` built under rootless Podman MUST set `APT::Sandbox::User "root";` before `apt-get update`.
3. **FastDDS `127.0.0.1` UDPv4-Only**: Use `--network=host`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, and `FASTRTPS_DEFAULT_PROFILES_FILE` (UDPv4-only, no SHM across user-namespace boundary).
4. **cuRobo v2 API**: Use `curobo.motion_planner.MotionPlanner` + `planner.warmup()`. Never import deprecated v1 `curobo.wrap`.
5. **Quaternion Order**: cuRobo v2 `Pose` uses **`wxyz`** (`[qw, qx, qy, qz]`). Convert explicitly from/to ROS 2 `geometry_msgs/Pose` (`xyzw`).
6. **SSOT & Cleanliness**: Derive robot/world configs from the same URDF/USD used by Isaac Sim 6.2. Zero hardcoded `/home/<user>/...` paths, private IPs, or S3 / Omniverse remote URLs.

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
- **Build**: `python3 scripts/curobo_podman_ctl.py build --dry-run`
- **Smoke**: `python3 scripts/curobo_podman_ctl.py smoke --dry-run`
- **Run**: `python3 scripts/curobo_podman_ctl.py run --script examples/curobo_ssot_motion_demo.py --dry-run`
- **Air-Gap Bundle**: `python3 scripts/curobo_podman_ctl.py save-tar --output robot-curobo-v2-jazzy.tar`

## References
- `references/curobo-v2-architecture.md` — cuRoboV2-Fast / cuRoboV2 / cuRobo v1 synthesis, v2 Python API, `wxyz` convention
- `references/podman-robot-infra-integration.md` — `mig-podman` flags, `APT::Sandbox::User=root`, persistent Warp/cuRobo cache, FastDDS XML, VRAM budgeting
- `references/troubleshooting-and-limits.md` — Common rootless Podman, CUDA/Warp JIT, FastDDS, and VRAM issues
