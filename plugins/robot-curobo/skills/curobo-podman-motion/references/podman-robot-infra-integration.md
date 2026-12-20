# Rootless Podman (`mig-podman`) & `robot-infra` v3.0 Integration

## 1. `robot-infra` v3.0 B3 + NAS 7-Mount Layout (Dual-Mode Podman) & Fixed Account
`robot-infra` v3.0 (`charts/robot-platform` + `charts/robot-workspace`) runs every tenant Pod as fixed account **`dev` (UID/GID `1000`, home `$HOME`)** with a **B3 + NAS 7-mount layout** (dual-mode local Podman storage) plus read-only Air-Gap `registries.conf`:

| Mount Path | Backend | Size / Mode | Survives Pod Restart | Impact on `robot-curobo` |
| :--- | :--- | :---: | :---: | :--- |
| `$HOME` | Personal NAS NFS PVC | `40Gi` (RWO) | **Yes** | Store persistent Warp/cuRobo JIT cache at `~/.local/curobo_cache/{warp,curobo}` (counts toward 40Gi / 85% alert). |
| `/opt/isaac-assets`, `/opt/robot-skills` | Shared NAS ROX PVC | Read-Only (`ROX`) | **Yes (RO)** | Shared offline Isaac assets and `robot-skill` bundle; never write here. |
| `/opt/isaac-sim` (optional) | Shared Binary ROX PVC | Read-Only (`ROX`) | **Yes (RO)** | Launch Kit 110 with `--portable-root "$ISAAC_KIT_PORTABLE_ROOT"` (default `~/.isaac-sim-6.2/kit`). |
| `~/.local/share/containers` | **Default**: Node-local NVMe PVC (`robot-local-path`, `/var/lib/robot-local-path`, `WaitForFirstConsumer`, `Retain`)<br>**Optional Legacy**: B3 `emptyDir` (`--containers-mode emptyDir`)<br>**Never NFS** | `60Gi` (`overlay`) | **Yes (same GPU node, PVC default)** / **No (legacy `emptyDir`)** | Default PVC mode keeps `localhost/robot-curobo:v2-jazzy` across Pod restarts on the same GPU node; in `emptyDir` mode (or cross-node rescheduling), reload via `load-tar` or pull from `registry.internal:5000`. Prune layers with `podman-prune-safe`. |
| `~/.cache` | Node-local `emptyDir` | `10Gi` | **No** | Still ephemeral even in `robot-local-path` PVC mode; Pod restart wipes Warp/CUDA JIT and forces cold recompile. |
| `/tmp` | Node-local `emptyDir` | `8Gi` | **No** | X11 sockets, scratch outputs (`/tmp/curobo_e2e`). |
| `/dev/shm` | RAM `emptyDir` (`Memory`) | `4Gi` | **No** | Selkies/Isaac/outer-Pod SHM (`ROS_FASTDDS_PROFILE=shm`). |
| `/run/user/1000` | RAM `emptyDir` (`Memory`) | `1Gi` | **No** | Podman `runroot`, `podman.sock`, dynamic XRDP TLS key. |
| `/etc/containers/registries.conf` | ConfigMap (`robot-registries-conf`) | `subPath` RO | Platform-managed | Pure Air-Gap HTTP-only (`insecure = true`) redirect to internal registry (e.g. `registry.internal:5000`). |

## 2. `mig-podman` Build & Run Flags
Inside `robot-infra` v3.0 Pods, `mig-podman` wraps rootless Podman with GPU/MIG device injection and auto-detects native `overlay` on `~/.local/share/containers`:
- **Build** (auto-injects `--network=host` when `/dev/net/tun` is absent under `mountTun: false`):
  ```bash
  mig-podman build --network=host \
    --build-arg BASE_IMAGE=registry.internal:5000/osrf/ros:jazzy-ros-base \
    -t localhost/robot-curobo:v2-jazzy -f docker/Dockerfile.curobo .
  ```
- **Run** (persistent NAS JIT cache by default; strict UDPv4-only FastDDS boundary):
  ```bash
  mig-podman run --rm --network=host --security-opt label=disable \
    -v "${CUROBO_CACHE_DIR:-$HOME/.local/curobo_cache/curobo}:/root/.cache/curobo:rw" \
    -v "${WARP_CACHE_DIR:-$HOME/.local/curobo_cache/warp}:/root/.cache/warp:rw" \
    -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml \
    -e FASTDDS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml \
    -e WARP_CACHE_DIR=/root/.cache/warp \
    -e CUROBO_CACHE_DIR=/root/.cache/curobo \
    -e PYTORCH_ALLOC_CONF=expandable_segments:True \
    localhost/robot-curobo:v2-jazzy
  ```

## 3. Single-UID Rootless Podman & 5 Remediation Tiers
In `robot-infra` Pods without `/etc/subuid` delegation, rootless Podman runs in **Single-UID mode** (`1000 -> 0`). Five remediation tiers handle this cleanly:
1. **`apt-get` sandbox bypass**: Add `RUN echo 'APT::Sandbox::User "root";' > /etc/apt/apt.conf.d/99sandbox` before `apt-get update` in `Dockerfile.curobo`.
2. **Host-networked builds**: Use `mig-podman build --network=host` (auto-injected when `/dev/net/tun` is absent) so DNS/APT/pip work without `pasta`/`slirp4netns`.
3. **Native `overlay` on Dual-Mode Local Disk**: `robot-infra` v3.0 mounts a `60Gi` local `ext4`/`xfs` volume at `~/.local/share/containers` — **default `robot-local-path` local NVMe PVC** (provisioned on `workload=robot-gpu` nodes via `rancher/local-path-provisioner:v0.0.39` + `busybox:1.38-musl`) or **optional legacy B3 `emptyDir`** (`--containers-mode emptyDir`, no provisioner needed; never NFS) — with `config/storage.conf` (`driver = "overlay"`, `ignore_chown_errors = "true"`). `vfs` is only a fallback when no local volume is mounted.
4. **Security label**: Pass `--security-opt label=disable` for GPU/MIG device access.
5. **Air-Gap Registry & Tarballs**: Rely on `/etc/containers/registries.conf` (`robot-registries-conf`). In default `robot-local-path` PVC mode, `localhost/robot-curobo:v2-jazzy` survives Pod restarts on the same GPU node; push custom builds to `registry.internal:5000/robot-curobo:v2-jazzy` (essential in `emptyDir` mode or for multi-tenant/cross-node sharing) or use `mig-podman save` / `mig-podman load`.

## 4. Isaac Sim 6.2 `:ro` PVC & `--portable-root`
- `/opt/isaac-sim`, `/opt/isaac-assets`, and `/opt/robot-skills` are mounted read-only (`:ro`) in multi-tenant `ROX` PVC Pods.
- Launch Isaac Sim 6.2 (Kit 110) with `--portable-root "$ISAAC_KIT_PORTABLE_ROOT"` (default `~/.isaac-sim-6.2/kit`) and optional `ISAAC_CACHE_ROOT` / `ISAAC_XDG_ROOT` overrides so Kit writes shader caches, logs, and extension state to writable user directories.

## 5. MoveIt 2 Jazzy Decoupled Architecture & FastDDS SHM Boundary
- `isaac_ros_cumotion` targets ROS 2 Humble and is not available as a native Jazzy binary in `robot-infra`.
- **Decoupled 2-layer architecture**:
  - **Outer Pod (`robot-infra` v3.0)**: Isaac Sim 6.2 (`isaacsim.ros2.bridge`) + MoveIt 2 Jazzy publish `/joint_states` and subscribe to `/joint_command`.
  - **Inner Container (`mig-podman`)**: cuRobo v2 `MotionPlanner` + `rclpy` node subscribes to `/joint_states`, plans collision-free trajectories, and publishes `/joint_command`.
- **FastDDS Boundary Rule**:
  - Outer Pod may opt into `ROS_FASTDDS_PROFILE=shm` (`/etc/ros/fastdds-shm.xml`, 64 MB SHM + UDPv4) for heavy **same-Pod** streams.
  - **Outer <-> Inner `mig-podman` MUST keep `/etc/ros/fastdds-localhost.xml` (`127.0.0.1` UDPv4-only, no SHM)** on BOTH `FASTRTPS_DEFAULT_PROFILES_FILE` and `FASTDDS_DEFAULT_PROFILES_FILE` unless `MIG_PODMAN_SHARE_IPC=1`. `curobo_podman_ctl.py` automatically strips outer SHM profiles when launching `mig-podman`.

## 6. Persistent vs. Ephemeral Warp/cuRobo JIT Cache & Air-Gap Docker Images Breakdown
- **Persistent NAS (Default)**: `~/.local/curobo_cache/{warp,curobo}` survives Pod recreation and rescheduling even though `~/.cache` (`10Gi` `emptyDir`) is always wiped, avoiding 30–90 s cold Warp/CUDA JIT recompiles (keep total `$HOME` usage below the `40Gi` / 85% alert threshold).
- **Ephemeral Local Opt-In**: Set `CUROBO_CACHE_MODE=ephemeral` (or `WARP_CACHE_DIR=$HOME/.cache/warp` + `CUROBO_CACHE_DIR=$HOME/.cache/curobo`) for faster node-local I/O when Pod restarts are rare.
- **Air-Gap Docker Images Breakdown** (see `robot-infra/doc/from-zero-deployment-guide.md`):
  - **Core Workspace**: `registry.internal:5000/robot-infra/workspace:3.0.0` (always required; Docker Hub `fritingo/robot-infra:v3.0.0`).
  - **`robot-local-path` PVC Mode ONLY** (**NOT needed** in `--containers-mode emptyDir`): `registry.internal:5000/rancher/local-path-provisioner:v0.0.39` + `registry.internal:5000/library/busybox:1.38-musl`.
  - **Inner cuRobo Runtime Image** (built from `docker/Dockerfile.curobo` on `BASE_IMAGE=ros:jazzy-ros-base` / `registry.internal:5000/library/ros:jazzy-ros-base`): `localhost/robot-curobo:v2-jazzy` / `registry.internal:5000/robot-curobo:v2-jazzy`.
  - **Offline Skill Bundle (NOT a runtime image)**: `fritingo/robot-curobo:v1.2.0` (`:v1`, `:latest`, base `busybox:1.38-musl`) — extracted once onto `/opt/robot-skills` ROX PVC alongside `fritingo/robot-skill:v3.3.0`.
- **Air-Gap Transfer**:
  - Export: `mig-podman save -o robot-curobo-v2-jazzy.tar localhost/robot-curobo:v2-jazzy`
  - Import: `mig-podman load -i robot-curobo-v2-jazzy.tar`
  - Or push/pull via internal HTTP registry configured in `/etc/containers/registries.conf`.

## 7. VRAM Budgeting Alongside Isaac Sim 6.2 RTX
- Isaac Sim 6.2 (Kit 110) RTX rendering + PhysX typically consumes **6–10 GB VRAM**.
- cuRobo v2 `MotionPlanner` + PyTorch + Warp requires **2–4 GB VRAM** (depending on batch size and collision world complexity).
- On 16 GB GPUs, cap PyTorch allocator (`PYTORCH_ALLOC_CONF=expandable_segments:True` or `max_split_size_mb:128`) or use MIG slices / reduced Isaac Sim render resolution during simultaneous L5–L6 closed-loop runs.
