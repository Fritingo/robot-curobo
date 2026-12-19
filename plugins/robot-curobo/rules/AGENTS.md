# Robot-cuRobo Rules (`robot-curobo` v1.2.0)

These rules govern all cuRobo v2 motion planning, rootless Podman container builds, and ROS 2 Jazzy / Isaac Sim 6.2 integrations in `robot-infra` v3.0 (fixed `dev` UID `1000`, B3 + NAS 7-mount layout, Air-Gap).

## 1. Rootless Podman-Only Isolation & B3 + NAS Storage
- **Never** run `pip install curobo` or build CUDA extensions on the host or inside the outer `robot-infra` Pod environment.
- **Always** run cuRobo v2 inside rootless Podman via `mig-podman` inside `robot-infra` (`--network=host`, `--security-opt label=disable`, `mig-podman` GPU/MIG passthrough).
- **Single-UID `apt-get` rule**: Every `Dockerfile` built under rootless Podman MUST include `APT::Sandbox::User "root";` (e.g. `echo 'APT::Sandbox::User "root";' > /etc/apt/apt.conf.d/99sandbox`) before `apt-get update` to prevent `_apt` user permission failures.
- **B3 + NAS Persistent JIT Cache**: In `robot-infra` v3.0 B3 + NAS, `~/.cache` (`10Gi` emptyDir) and `~/.local/share/containers` (`60Gi` emptyDir native `overlay`) are **ephemeral** (wiped on Pod restart), whereas `~` (`40Gi` NAS PVC) is **persistent**. Default Warp/cuRobo JIT caches to persistent NAS `~/.local/curobo_cache/{warp,curobo}` (counts toward 40Gi NAS quota / 85% alert) or override explicitly via `WARP_CACHE_DIR` / `CUROBO_CACHE_DIR` (or `CUROBO_CACHE_MODE=ephemeral` to trade persistence for local NVMe speed).
- **Air-Gap Registry & Pruning**: Respect `/etc/containers/registries.conf` (`robot-registries-conf`, HTTP-only internal mirror); push custom images to the internal registry or use `mig-podman save`/`load` tarballs, and run `podman-prune-safe` to stay below the `60Gi` `emptyDir` limit.
- **Read-Only Shared Mounts**: Treat `/opt/isaac-assets`, `/opt/robot-skills`, and optional `/opt/isaac-sim` as strictly read-only (`ROX`); direct Isaac Sim 6.2 writes via `--portable-root "$ISAAC_KIT_PORTABLE_ROOT"` (default `~/.isaac-sim-6.2/kit`), `ISAAC_CACHE_ROOT`, and `ISAAC_XDG_ROOT`.

## 2. FastDDS `127.0.0.1` UDPv4-Only Networking
- Outer `robot-infra` (Isaac Sim 6.2) and inner `mig-podman` (cuRobo v2) communicate over `--network=host` using **UDPv4-only `127.0.0.1`** FastDDS.
- Always set `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_DOMAIN_ID` (matching outer Pod), `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, and BOTH `FASTRTPS_DEFAULT_PROFILES_FILE` and `FASTDDS_DEFAULT_PROFILES_FILE` to `/etc/ros/fastdds-localhost.xml`.
- **Never** leak outer `ROS_FASTDDS_PROFILE=shm` (`/etc/ros/fastdds-shm.xml`) across the outer<->inner `mig-podman` boundary unless `MIG_PODMAN_SHARE_IPC=1`; rootless IPC isolation breaks cross-container FastDDS SHM.

## 3. cuRobo v2 API & `wxyz` Quaternion Convention
- Use cuRobo v2 APIs (`curobo.motion_planner.MotionPlanner`, `curobo.types.Pose`, `curobo.types.JointState`, `curobo.types.WorldConfig`).
- **Never** import deprecated cuRobo v1 `curobo.wrap` modules (`MotionGen`, `IkSolver` from `curobo.wrap.reacher.*`).
- **Quaternion order**: cuRobo v2 `Pose` uses **`wxyz`** (`[qw, qx, qy, qz]`), matching Isaac Sim 6.x (`isaacsim.core`) and `pxr.Gf.Quatd`. ROS 2 `geometry_msgs/Pose` uses **`xyzw`** — always convert explicitly at the ROS 2 <-> cuRobo boundary.
- **Warmup**: Always call `planner.warmup()` before timing or executing closed-loop planning queries.

## 4. SSOT & L0-L6 Verification Gate
- **Single Source of Truth (SSOT)**: Derive robot kinematics/collision spheres from the same URDF/USD used by Isaac Sim 6.2 and MoveIt 2; never hardcode duplicate link dimensions or world obstacles.
- **No hardcoded secrets or environment paths**: Zero hardcoded `/home/<user>/...` paths (use `~` or `$HOME`), private IPs, or S3 / Omniverse remote URLs in any `.py`, `.sh`, or `.md` file.
- **L0-L6 Gate**:
  - `L0`: `curobo_podman_preflight.py` + `validate_curobo_skill.py --strict`
  - `L1`: `validate_isaac_ros.py --plugin-dir ... --strict`
  - `L2`: `mig-podman run --rm` GPU/CUDA/Warp/cuRobo smoke + outer<->inner FastDDS `127.0.0.1` ping
  - `L3-L6`: SSOT robot config generation, `MotionPlanner.warmup()` + obstacle-avoiding trajectory, and Isaac Sim 6.2 ROS 2 Jazzy closed-loop execution.
