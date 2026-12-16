# Robot-cuRobo Rules (`robot-curobo`)

These rules govern all cuRobo v2 motion planning, rootless Podman container builds, and ROS 2 Jazzy / Isaac Sim 6.2 integrations in `robot-infra` minimal Pods.

## 1. Rootless Podman-Only Isolation
- **Never** run `pip install curobo` or build CUDA extensions on the host or inside the outer `robot-infra` Pod environment.
- **Always** run cuRobo v2 inside rootless Podman via `mig-podman` inside `robot-infra` (`--network=host`, `--security-opt label=disable`, `--device nvidia.com/gpu=all` or `mig-podman` GPU passthrough).
- **Single-UID `apt-get` rule**: Every `Dockerfile` built under rootless Podman MUST include `APT::Sandbox::User "root";` (e.g. `echo 'APT::Sandbox::User "root";' > /etc/apt/apt.conf.d/99sandbox`) before `apt-get update` to prevent `_apt` user permission failures.
- **Persistent JIT cache**: Always mount a persistent volume or host directory for Warp and cuRobo compiled kernels (`~/.cache/warp`, `~/.cache/curobo` or `/opt/curobo_cache`) so cold-start compilation is not repeated.

## 2. FastDDS `127.0.0.1` UDPv4-Only Networking
- Outer `robot-infra` (Isaac Sim 6.2) and inner `mig-podman` (cuRobo v2) communicate over `--network=host` using **UDPv4-only `127.0.0.1`** FastDDS.
- Always set `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_DOMAIN_ID` (matching outer Pod), and `FASTRTPS_DEFAULT_PROFILES_FILE` pointing to the `127.0.0.1` UDPv4-only XML profile.
- **Never** enable shared-memory (`SHM`) transport across the Podman boundary; rootless user-namespace IPC isolation breaks FastDDS SHM.

## 3. cuRobo v2 API & `wxyz` Quaternion Convention
- Use cuRobo v2 APIs (`curobo.motion_planner.MotionPlanner`, `curobo.types.Pose`, `curobo.types.JointState`, `curobo.types.WorldConfig`).
- **Never** import deprecated cuRobo v1 `curobo.wrap` modules (`MotionGen`, `IkSolver` from `curobo.wrap.reacher.*`).
- **Quaternion order**: cuRobo v2 `Pose` uses **`wxyz`** (`[qw, qx, qy, qz]`), matching Isaac Sim 6.x (`isaacsim.core`) and `pxr.Gf.Quatd`. ROS 2 `geometry_msgs/Pose` uses **`xyzw`** — always convert explicitly at the ROS 2 <-> cuRobo boundary.
- **Warmup**: Always call `planner.warmup()` before timing or executing closed-loop planning queries.

## 4. SSOT & L0-L6 Verification Gate
- **Single Source of Truth (SSOT)**: Derive robot kinematics/collision spheres from the same URDF/USD used by Isaac Sim 6.2 and MoveIt 2; never hardcode duplicate link dimensions or world obstacles.
- **No hardcoded secrets or environment paths**: Zero hardcoded `/home/<user>/...` paths, private IPs, or S3 / Omniverse remote URLs in any `.py`, `.sh`, or `.md` file.
- **L0-L6 Gate**:
  - `L0`: `curobo_podman_preflight.py` + `validate_curobo_skill.py --strict`
  - `L1`: `validate_isaac_ros.py --plugin-dir ... --strict`
  - `L2`: `mig-podman run --rm` GPU/CUDA/Warp/cuRobo smoke + outer<->inner FastDDS `127.0.0.1` ping
  - `L3-L6`: SSOT robot config generation, `MotionPlanner.warmup()` + obstacle-avoiding trajectory, and Isaac Sim 6.2 ROS 2 Jazzy closed-loop execution.
