# E2E cuRobo v2 + Isaac Sim 6.2 Verification Report

## 1. Environment & Container Stack
- **Outer Container (`robot-infra`)**: Ubuntu 24.04 + ROS 2 Jazzy + Isaac Sim 6.2 (`/opt/isaac-sim` mounted `:ro`, writable kit root `$HOME/.isaac-sim-6.2/kit`), `ffmpeg 6.1.1`.
- **Inner Container (`localhost/robot-curobo:v2-jazzy`)**: Built via `mig-podman build` (auto `--network=host` when `/dev/net/tun` is absent) from `docker/Dockerfile.curobo`, zero `PYTORCH_CUDA_ALLOC_CONF` warning (`PYTORCH_ALLOC_CONF=expandable_segments:True`).
- **GPU**: NVIDIA GeForce RTX 4070 Ti SUPER (`16376 MiB` total VRAM).

## 2. L0 Preflight & Warp Cache Benchmark
- **L0 Preflight**: `curobo_podman_preflight.py --pretty` -> `READY` (`fastdds_profile_exists: True`, `isaac_sim_ro_dir.read_only: True`, `curobo_image_present: True`).
- **Cold Warp JIT (`build_curobo_robot_cfg.py --verify`)**: `31.85 s` wall time (12 Warp kernels compiled).
- **Warm Warp Cache (`build_curobo_robot_cfg.py --verify`)**: `25.01 s` wall time (all 12 Warp kernels loaded from `/root/.cache/warp/1.20.1` in ~`28 ms` total).
- **Persistent Server (`curobo_planner_server.py --self-test`)**: Single warmup `21,885.35 ms`, followed by 3 consecutive ROS 2 queries in `8.57 ms` (`34` pts), `187.2 ms` (`37` pts), and `7.32 ms` (`21` pts) with zero re-warmup.

## 3. Full Live-GPU Closed-Loop E2E Results
- **Simultaneous Peak GPU VRAM** (Isaac Sim 6.2 RTX + inner `mig-podman` cuRobo v2): `2755 MiB / 16376 MiB` (`54%` GPU utilization).
- **Closed-Loop Trajectory Execution** (`run_e2e_curobo.sh --mode closed-loop --probe-advanced`, `closed_loop_ready: true`):
  - `Target1_Red`: `success: true`, `plan_ms: 26.1`, `waypoints: 27`, `max_q_error_rad: 0.0111`, `ee_error_cm: 1.008`, `ee_actual_tf: [0.6349, -0.4826, 0.4655]`
  - `Target2_Green`: `success: true`, `plan_ms: 29.41`, `waypoints: 37`, `max_q_error_rad: 0.0113`, `ee_error_cm: 1.039`, `ee_actual_tf: [0.6311, 0.4796, 0.5008]`
  - `Target3_Blue`: `success: true`, `plan_ms: 12.6`, `waypoints: 21`, `max_q_error_rad: 0.0096`, `ee_error_cm: 0.943`, `ee_actual_tf: [0.4982, 0.025, 0.9772]`
- **Naive Linear vs. cuRobo Collision Check (`CentralPillar` 0.68 m)**:
  - Naive linear joint-space interpolation (`/check_state_validity`, 21 samples): **`7 / 21` colliding states**.
  - cuRobo `Target2_Green` (`37` waypoints): **`0 / 37` colliding states** (`curobo_target2_success: true`).

## 4. Visual Assets
- **L0 Preflight**: [01_podman_curobo_preflight.png](assets/e2e-curobo/01_podman_curobo_preflight.png)
- **Isaac Sim 6.2 RTX Scene (`1280x720`)**: [03_isaac_curobo_scene.png](assets/e2e-curobo/03_isaac_curobo_scene.png)
- **Keyframes**: [Home](assets/e2e-curobo/04a_isaac_home.png) · [Target1_Red](assets/e2e-curobo/04b_isaac_target1.png) · [Target2_Green](assets/e2e-curobo/04c_isaac_target2.png) · [Target3_Blue](assets/e2e-curobo/04d_isaac_target3.png)
- **RViz2 Sync (`Global Status: Ok`)**: [04e_rviz2_curobo_sync.png](assets/e2e-curobo/04e_rviz2_curobo_sync.png)
- **H.264 MP4 Recording (`1280x720`, 20 fps)**: [e2e_curobo_arm.mp4](assets/e2e-curobo/e2e_curobo_arm.mp4) (`506 KB`)
- **Preview GIF (`640x360`, 10 fps)**: [e2e_curobo_arm_preview.gif](assets/e2e-curobo/e2e_curobo_arm_preview.gif) (`1.8 MB`)

## 5. Obstacle-Avoidance Improvement Plan (避障改進方案)
1. **Static SSOT `Cuboid` -> Live GPU ESDF/TSDF (`curobo.perception.Mapper`)**: Feed Isaac Sim RTX depth camera (`/depth` + `/camera_info`) into `Mapper(MapperCfg(extent_meters_xyz=(2.0, 2.0, 2.0)))` for real-time dynamic obstacle avoidance.
2. **Offline Trajectory -> 100 Hz Reactive Avoidance (`ModelPredictiveControl` + `curobo.servo`)**: Call `mpc.setup()` in `curobo_planner_server.py` for 100 Hz closed-loop reactive avoidance alongside `TrajectoryTimeOpt` torque-limited scheduling.
3. **Sphere-Fit Precision & Safety Margin**: Tighten `RobotBuilder` collision sphere coverage and enforce dynamic velocity/acceleration scaling near obstacles (ISO/TS 15066 SSM).
4. **Typed ROS 2 Action Interface**: Upgrade `curobo_planner_server.py` from `std_msgs/String` JSON to a typed ROS 2 Action supporting preemption and cancellation.
