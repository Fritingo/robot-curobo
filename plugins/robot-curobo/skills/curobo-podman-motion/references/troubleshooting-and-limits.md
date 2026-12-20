# Troubleshooting & Operational Limits

## 1. Rootless Podman Single-UID (`_apt` / `setgroups` / `storage_driver`)
- **Symptom**: `E: Method http has died unexpectedly`, `setgroups 65534 failed`, or slow `vfs` builds during `mig-podman build`.
- **Fix**:
  1. Ensure `echo 'APT::Sandbox::User "root";' > /etc/apt/apt.conf.d/99sandbox` runs before `apt-get update`.
  2. Always build with `mig-podman build --network=host` (auto-injected when `/dev/net/tun` is absent under `mountTun: false`).
  3. Confirm `~/.local/share/containers` is mounted on the node-local `robot-local-path` NVMe PVC (`60Gi`, default) or legacy B3 `emptyDir` (`60Gi`, never NFS) so `curobo_podman_preflight.py` reports `storage_driver: overlay` instead of `vfs`.

## 2. FastDDS Discovery Fails Between Outer Pod and Inner `mig-podman`
- **Symptom**: `ros2 topic list` inside `mig-podman` does not see `/joint_states` from Isaac Sim 6.2, or messages drop when outer Pod uses `ROS_FASTDDS_PROFILE=shm`.
- **Fix**:
  1. Verify `--network=host` is passed to `mig-podman run`.
  2. Verify `ROS_DOMAIN_ID` matches on both sides and `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.
  3. Verify `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` and BOTH `FASTRTPS_DEFAULT_PROFILES_FILE` and `FASTDDS_DEFAULT_PROFILES_FILE` point to `/etc/ros/fastdds-localhost.xml` (`127.0.0.1` UDPv4-only, no SHM). Do not leak `/etc/ros/fastdds-shm.xml` across isolated `/dev/shm` unless `MIG_PODMAN_SHARE_IPC=1`.

## 3. Isaac Sim 6.2 `:ro` PVC Permission Errors
- **Symptom**: Isaac Sim 6.2 fails to write shader caches or extension state when `/opt/isaac-sim`, `/opt/isaac-assets`, or `/opt/robot-skills` are mounted `:ro` (multi-tenant `ROX` PVC).
- **Fix**: Pass `--portable-root "${ISAAC_KIT_PORTABLE_ROOT:-$HOME/.isaac-sim-6.2/kit}"` (plus optional `ISAAC_CACHE_ROOT` / `ISAAC_XDG_ROOT`) to Kit 110 and verify `isaac_kit_portable_root_writable` in `curobo_podman_preflight.py`.

## 4. Cold `MotionPlanner.warmup()` After Pod Restart (B3 + NAS Cache)
- **Symptom**: First `warmup()` takes 30–90 seconds again after every Pod restart (even when `localhost/robot-curobo:v2-jazzy` persisted on `robot-local-path`).
- **Cause**: Even in default `robot-local-path` PVC mode, `~/.cache` is **STILL an ephemeral `10Gi` `emptyDir`** wiped on Pod recreation.
- **Fix**: Keep `WARP_CACHE_DIR` / `CUROBO_CACHE_DIR` on persistent NAS `~/.local/curobo_cache/{warp,curobo}` (default in `curobo_podman_ctl.py` and `run_e2e_curobo.sh`). Check `cache_persistence` in `curobo_podman_preflight.py`.

## 5. Air-Gap Image Pull / Container Storage Persistence & Eviction
- **Symptom**: `mig-podman pull`/`build` fails to reach `docker.io`, built image disappears after Pod restart, or Pod triggers `RobotTenantEmptyDirUsageHigh` / eviction.
- **Fix**:
  1. Verify `/etc/containers/registries.conf` (`robot-registries-conf` ConfigMap) is mounted (`registries_conf` in preflight) and pass `--base-image registry.internal:5000/library/ros:jazzy-ros-base` (or `osrf/ros:jazzy-ros-base`, or use `load-tar`). Note `fritingo/robot-curobo:v1.2.0` is an offline skill bundle zip, NOT a runnable cuRobo image (`localhost/robot-curobo:v2-jazzy`).
  2. In **default `robot-local-path` PVC mode** (`WaitForFirstConsumer`, `Retain`), `localhost/robot-curobo:v2-jazzy` survives Pod restarts on the same GPU node. In **optional legacy `--containers-mode emptyDir` mode** (or when rescheduling across GPU nodes), `~/.local/share/containers` resets — push custom images to `registry.internal:5000/robot-curobo:v2-jazzy` or reload via `load-tar`.
  3. Run `podman-prune-safe` regularly to stay below the `60Gi` container storage quota, keep transient `~/.cache` + `/tmp` below the `18Gi` ephemeral alert budget in default PVC mode (`78Gi` in `emptyDir` mode), and keep `$HOME` under `40Gi` (85% NAS PVC alert).

## 6. `cudaErrorMemoryAllocation` Alongside Isaac Sim 6.2
- **Symptom**: OOM when launching cuRobo while Isaac Sim RTX is active.
- **Fix**: Check `nvidia-smi` free VRAM; keep `PYTORCH_ALLOC_CONF=expandable_segments:True` (or `max_split_size_mb:128`), reduce `num_trajopt_seeds` / `num_ik_seeds`, or run Isaac Sim headless (`--no-window`) during batch planning.
