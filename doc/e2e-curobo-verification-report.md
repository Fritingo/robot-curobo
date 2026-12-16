# E2E cuRobo v2 + Isaac Sim 6.2 Verification Report

## 1. Environment & Container Stack
- **Outer Container (`robot-infra`)**: Ubuntu 24.04 + ROS 2 Jazzy + Isaac Sim 6.2 (`/opt/isaac-sim` mounted `:ro`, writable kit root `$HOME/.isaac-sim-6.2/kit`).
- **Inner Container (`localhost/robot-curobo:v2-jazzy`)**: Built via `mig-podman build --network=host` from `docker/Dockerfile.curobo`, verified imports: `control_msgs.action`, `visualization_msgs.msg`, `rclpy`, `curobo`, `warp`, `torch`.
- **GPU**: NVIDIA GeForce RTX 4070 Ti SUPER (16376 MiB total VRAM).

## 2. L0 Preflight & Warp Cache Benchmark
- **L0 Preflight**: `curobo_podman_preflight.py --pretty` -> `READY` (`fastdds_profile_exists: True`, `isaac_sim_ro_dir.read_only: True`, `curobo_image_present: True`).
- **Cold Warp JIT (`build_curobo_robot_cfg.py --verify`)**: `31.85 s` wall time (12 Warp kernels compiled; e.g. `_lm_step_template_b6b187eb` `4115.39 ms`, `curobo._src.geom.transform` `582.33 ms`, `_goalset_pose_distance_template` `457.89 ms`).
- **Warm Warp Cache (`build_curobo_robot_cfg.py --verify`)**: `25.01 s` wall time (all 12 Warp kernels loaded from `/root/.cache/warp/1.20.1` in `0.31 ms`–`23.23 ms`, ~`28 ms` total kernel load).

## 3. Advanced cuRobo v2 Module Probe
Executed `curobo_ros2_demo.py --mode plan-only --probe-advanced`:
- `curobo.motion_planner.TrajectoryTimeOpt`: `false`
- `curobo.motion_planner.ModelPredictiveControl`: `false`
- `curobo.perception.Esdf`: `false`

## 4. Full Live-GPU Closed-Loop E2E Results
- **Simultaneous Peak GPU VRAM** (Isaac Sim 6.2 RTX + inner `mig-podman` cuRobo v2): `3258 MiB / 16376 MiB` (40% GPU utilization).
- **Closed-Loop Trajectory Execution** (`run_e2e_curobo.sh --mode closed-loop`, `closed_loop_ready: true`):
  - `Target1_Red`: `success: true`, `plan_ms: 7.03`, `waypoints: 1024`, `ee_actual_tf: [0.6349, -0.4826, 0.4654]`
  - `Target2_Green`: `success: true`, `plan_ms: 232.39`, `waypoints: 1024`, `ee_actual_tf: [0.7889, -0.1205, 0.4756]`
  - `Target3_Blue`: `success: true`, `plan_ms: 19.52`, `waypoints: 1024`, `ee_actual_tf: [0.79, -0.0947, 0.5957]`
- **Visual Assets**:
  - `doc/assets/e2e-curobo/01_podman_curobo_preflight.png`
  - `doc/assets/e2e-curobo/03_isaac_curobo_scene.png`
  - `doc/assets/e2e-curobo/04a_curobo_target1_red.png`
  - `doc/assets/e2e-curobo/04b_curobo_target2_avoidance.png`
  - `doc/assets/e2e-curobo/04c_curobo_target3_blue.png`
  - `doc/assets/e2e-curobo/04d_curobo_final_pose.png`
  - `doc/assets/e2e-curobo/04e_rviz2_curobo_sync.png`
  - `doc/assets/e2e-curobo/e2e_curobo_arm_preview.gif` (1.8 MB)

## 5. Remaining Items Needing Improvement
1. `build_curobo_robot_cfg.py --verify` currently reports `MotionPlanner verify: success=False` on the single-pose `GoalToolPose` check because the default quaternion `[1, 0, 0, 0]` is not reachable at `Target1_Red` without IK orientation relaxation.
2. `ffmpeg` is not installed in `robot-infra` or on the host, so MP4 encoding was skipped in favor of `e2e_curobo_arm_preview.gif` (1.8 MB).
3. `robot-infra` had no active X11 server on `DISPLAY=:0` during this run, so `04e_rviz2_curobo_sync.png` was retained from the prior synchronized RViz2 capture while MoveIt 2 `move_group` + `isaac_trajectory_controller` ran headless.
