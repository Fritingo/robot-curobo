# cuRobo v2 Architecture & Python API Reference

## 1. Research Lineage
- **cuRobo v1 (arXiv:2310.17274)**: Parallelized GPU-accelerated IK, trajectory optimization (L-BFGS / MPPI), and sphere-based collision checking (`curobo.wrap.reacher.*` — **deprecated in v2**).
- **cuRoboV2 (arXiv:2603.05493)**: Redesigned modular `MotionPlanner` architecture with unified kinematics, differentiable collision/SDF evaluation, and CUDA/Warp kernel fusion.
- **cuRoboV2-Fast (arXiv:2611.06913)**: Sub-millisecond/low-millisecond replanning via pre-warmed CUDA graphs, persistent Warp/cuRobo JIT kernel caching, and batched trajectory optimization.

## 2. cuRobo v2 Python API Conventions
Always use the v2 module hierarchy:
- `curobo.motion_planner.MotionPlanner` (replaces v1 `MotionGen`)
- `curobo.types.Pose`, `curobo.types.JointState`, `curobo.types.WorldConfig`
- **Mandatory Warmup**: Call `planner.warmup()` once after `MotionPlanner` initialization to compile Warp/CUDA kernels and capture CUDA graphs before timing or closed-loop control.

## 3. Quaternion Order (`wxyz` vs `xyzw`)
- **cuRobo v2 `Pose`**: `[qw, qx, qy, qz]` (**`wxyz`**), matching Isaac Sim 6.x (`isaacsim.core`) and USD (`pxr.Gf.Quatd`).
- **ROS 2 `geometry_msgs/Pose`**: `{x, y, z, w}` (**`xyzw`**).
- Always convert explicitly at the ROS 2 <-> cuRobo boundary:
  - ROS 2 -> cuRobo: `[msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z]`
  - cuRobo -> ROS 2: `(x=q[1], y=q[2], z=q[3], w=q[0])`
