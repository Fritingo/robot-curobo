# Troubleshooting & Operational Limits

## 1. Rootless Podman Single-UID (`_apt` / `setgroups` / `storage_driver`)
- **Symptom**: `E: Method http has died unexpectedly`, `setgroups 65534 failed`, or slow builds during `mig-podman build`.
- **Fix**:
  1. Ensure `echo 'APT::Sandbox::User "root";' > /etc/apt/apt.conf.d/99sandbox` runs before `apt-get update`.
  2. Always build with `mig-podman build --network=host`.
  3. If `/etc/subuid` is empty (single-UID mode), `curobo_podman_preflight.py` reports `single_uid_mode: true` and `storage_driver` (`overlay` vs `vfs`).

## 2. FastDDS Discovery Fails Between Outer Pod and Inner `mig-podman`
- **Symptom**: `ros2 topic list` inside `mig-podman` does not see `/joint_states` from Isaac Sim 6.2.
- **Fix**:
  1. Verify `--network=host` is passed to `mig-podman run`.
  2. Verify `ROS_DOMAIN_ID` matches on both sides and `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.
  3. Verify `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` and `FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml` (`127.0.0.1` UDPv4-only XML, no SHM).

## 3. Isaac Sim 6.2 `:ro` PVC Permission Errors
- **Symptom**: Isaac Sim 6.2 fails to write shader caches or extension state when `/opt/isaac-sim` is mounted `:ro` (e.g., multi-tenant `ROX` PVC).
- **Fix**: Pass `--portable-root "${ISAAC_KIT_PORTABLE_ROOT:-$HOME/.isaac-sim-6.2/kit}"` to Kit 110 and verify `isaac_kit_portable_root_writable` in `curobo_podman_preflight.py`.

## 3. Slow First-Run `MotionPlanner.warmup()`
- **Symptom**: First `warmup()` takes 30–90 seconds.
- **Fix**: Mount persistent `/root/.cache/warp` and `/root/.cache/curobo` volumes so subsequent runs reuse compiled `.so`/PTX kernels.

## 4. `cudaErrorMemoryAllocation` Alongside Isaac Sim 6.2
- **Symptom**: OOM when launching cuRobo while Isaac Sim RTX is active.
- **Fix**: Check `nvidia-smi` free VRAM; reduce `num_trajopt_seeds` / `num_ik_seeds` or run Isaac Sim headless (`--no-window`) during batch planning.
