# Rootless Podman (`mig-podman`) & `robot-infra` Integration

## 1. `mig-podman` Build & Run Flags
Inside `robot-infra` minimal Pods, `mig-podman` wraps rootless Podman with GPU/MIG device injection:
- **Build**:
  ```bash
  mig-podman build --network=host -t localhost/robot-curobo:v2-jazzy -f docker/Dockerfile.curobo .
  ```
- **Run**:
  ```bash
  mig-podman run --rm --network=host --security-opt label=disable \
    -v "${CUROBO_CACHE_DIR:-$HOME/.cache/curobo}:/root/.cache/curobo:rw" \
    -v "${WARP_CACHE_DIR:-$HOME/.cache/warp}:/root/.cache/warp:rw" \
    -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
    -e FASTDDS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml \
    -e WARP_CACHE_DIR=/root/.cache/warp \
    -e CUROBO_CACHE_DIR=/root/.cache/curobo \
    -e PYTORCH_ALLOC_CONF=expandable_segments:True \
    localhost/robot-curobo:v2-jazzy
  ```

## 2. Single-UID Rootless Podman & 5 Remediation Tiers
In `robot-infra` minimal Pods without `/etc/subuid` delegation, rootless Podman runs in **Single-UID mode**. Five remediation tiers handle this cleanly:
1. **`apt-get` sandbox bypass**: Add `RUN echo 'APT::Sandbox::User "root";' > /etc/apt/apt.conf.d/99sandbox` before `apt-get update` in `Dockerfile.curobo`.
2. **Host-networked builds**: Use `mig-podman build --network=host` so DNS/APT/pip work without `slirp4netns` or `pasta` userns network setup.
3. **Storage driver**: Prefer `overlay` (or `fuse-overlayfs`) when available; `vfs` works in single-UID fallback at higher disk/I/O cost.
4. **Security label**: Pass `--security-opt label=disable` for GPU/CDI device access.
5. **Pre-built air-gap tarballs**: Use `mig-podman save` / `mig-podman load` when cluster build nodes lack registry or network access.

## 3. Isaac Sim 6.2 `:ro` PVC & `--portable-root`
- `/opt/isaac-sim` is mounted read-only (`:ro`) in multi-tenant `ROX` PVC Pods.
- Launch Isaac Sim 6.2 (Kit 110) with `--portable-root "$ISAAC_KIT_PORTABLE_ROOT"` (default `~/.isaac-sim-6.2/kit`) so Kit writes shader caches, logs, and extension state to a writable user directory.

## 4. MoveIt 2 Jazzy Decoupled Architecture (Outer <-> Inner FastDDS `127.0.0.1` UDPv4-Only)
- `isaac_ros_cumotion` targets ROS 2 Humble and is not available as a native Jazzy binary in `robot-infra`.
- **Decoupled 2-layer architecture**:
  - **Outer Pod (`robot-infra`)**: Isaac Sim 6.2 (`isaacsim.ros2.bridge`) publishes `/joint_states` and subscribes to `/joint_command`.
  - **Inner Container (`mig-podman`)**: cuRobo v2 `MotionPlanner` + `rclpy` node subscribes to `/joint_states`, plans collision-free trajectories, and publishes `/joint_command`.
  - Both share `--network=host` and communicate over `127.0.0.1` UDPv4-only (`FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`) with SHM disabled.

## 4. Persistent Warp/cuRobo JIT Cache & Air-Gap Bundle
- **JIT Cache**: Mount persistent host/Pod directories to `/root/.cache/warp` and `/root/.cache/curobo` so `planner.warmup()` does not recompile kernels on every container start.
- **Air-Gap Transfer**:
  - Export: `mig-podman save -o robot-curobo-v2-jazzy.tar localhost/robot-curobo:v2-jazzy`
  - Import: `mig-podman load -i robot-curobo-v2-jazzy.tar`

## 5. VRAM Budgeting Alongside Isaac Sim 6.2 RTX
- Isaac Sim 6.2 (Kit 110) RTX rendering + PhysX typically consumes **6–10 GB VRAM**.
- cuRobo v2 `MotionPlanner` + PyTorch + Warp requires **2–4 GB VRAM** (depending on batch size and collision world complexity).
- On 16 GB GPUs, cap PyTorch allocator (`PYTORCH_ALLOC_CONF=max_split_size_mb:128`) or use MIG slices / reduced Isaac Sim render resolution during simultaneous L5–L6 closed-loop runs.
