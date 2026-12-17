#!/usr/bin/env python3
"""Generate cuRobo v2 robot config YAML for custom_arm from SSOT and verify MotionPlanner."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import yaml

from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
from curobo.types import DeviceCfg, GoalToolPose, JointState


DEFAULT_E2E_DIR = os.environ.get(
    "E2E_CUSTOM_ARM_DIR", "/workspace/robot-infra/examples/e2e_custom_arm"
)
DEFAULT_URDF = (
    f"{DEFAULT_E2E_DIR}/ros2_ws/src/custom_arm_moveit_config/urdf/custom_arm.urdf"
)
DEFAULT_ROBOT_SPEC = os.environ.get(
    "E2E_ROBOT_SPEC_YAML", f"{DEFAULT_E2E_DIR}/spec/robot_spec.yaml"
)
DEFAULT_SCENARIO = os.environ.get(
    "E2E_SCENARIO_YAML", f"{DEFAULT_E2E_DIR}/spec/scenario_targets.yaml"
)
DEFAULT_OUT = "/tmp/curobo_e2e/custom_arm_curobo.yml"


def _spheres_for_link(name: str, length: float, radius: float) -> list[dict]:
    """Derive overlapping collision spheres interior to [0.15*L, 0.85*L] to avoid 2-hop joint false collisions."""
    r = round(radius, 4)
    step_max = max(radius * 0.9, 0.04)
    count = max(2, int(round((length * 0.7) / step_max)) + 1)
    return [
        {
            "center": [0.0, 0.0, round(length * (0.15 + 0.70 * i / (count - 1)), 4)],
            "radius": r,
        }
        for i in range(count)
    ]


def build_robot_cfg_dict(urdf_path: str, robot_spec: dict) -> dict:
    """Build a cuRobo v2 robot_cfg dictionary from SSOT robot_spec.yaml."""
    links = robot_spec["links"]
    joints = robot_spec["joints"]

    collision_link_names = [lnk["name"] for lnk in links]
    collision_spheres = {
        lnk["name"]: _spheres_for_link(lnk["name"], float(lnk["length"]), float(lnk["radius"]))
        for lnk in links
    }

    self_collision_ignore: dict[str, list[str]] = {name: [] for name in collision_link_names}
    for j in joints:
        p, c = j["parent"], j["child"]
        if p in self_collision_ignore and c not in self_collision_ignore[p]:
            self_collision_ignore[p].append(c)
        if c in self_collision_ignore and p not in self_collision_ignore[c]:
            self_collision_ignore[c].append(p)

    self_collision_buffer = {name: 0.01 for name in collision_link_names}
    joint_names = [j["name"] for j in joints]
    n_joints = len(joint_names)

    return {
        "robot_cfg": {
            "kinematics": {
                "urdf_path": urdf_path,
                "base_link": robot_spec.get("base_link", "base_link"),
                "tool_frames": [robot_spec.get("ee_link", "ee_link")],
                "collision_link_names": collision_link_names,
                "collision_spheres": collision_spheres,
                "collision_sphere_buffer": 0.005,
                "self_collision_ignore": self_collision_ignore,
                "self_collision_buffer": self_collision_buffer,
                "cspace": {
                    "joint_names": joint_names,
                    "default_joint_position": [0.0] * n_joints,
                    "null_space_weight": [1.0] * n_joints,
                    "cspace_distance_weight": [1.0] * n_joints,
                    "max_jerk": 500.0,
                    "max_acceleration": 15.0,
                },
            }
        }
    }


def verify_motion_planner(cfg_path: str, scenario: dict, robot_spec: dict) -> None:
    """Initialize MotionPlanner with SSOT obstacle and plan a test query."""
    obs = scenario["obstacle"]
    obs_pose = [float(v) for v in obs["position"]] + [1.0, 0.0, 0.0, 0.0]
    world_cfg = {
        "cuboid": {
            obs["name"]: {
                "dims": [float(v) for v in obs["size"]],
                "pose": obs_pose,
            }
        }
    }
    planner_cfg = MotionPlannerCfg.create(
        robot=cfg_path,
        scene_model=world_cfg,
    )
    planner = MotionPlanner(planner_cfg)
    planner.warmup(enable_graph=True)

    joint_names = [j["name"] for j in robot_spec["joints"]]
    device_cfg = DeviceCfg()
    start_state = JointState.from_position(
        device_cfg.to_device([[0.0] * len(joint_names)]),
        joint_names=joint_names,
    )
    seed_q = JointState.from_position(
        device_cfg.to_device([[float(v) for v in scenario["targets"][0]["seed_q"]]]),
        joint_names=joint_names,
    )
    ee_pose = planner.ik_solver.kinematics.compute_kinematics(seed_q).tool_poses.get_link_pose("ee_link")
    goal_pose = GoalToolPose.from_poses({"ee_link": ee_pose})
    result = planner.plan_pose(goal_pose, start_state)
    success = bool(result.success.item()) if result is not None and result.success is not None else False
    print(f"MotionPlanner verify: success={success}")


def main() -> int:
    parser = argparse.ArgumentParser(description="Build cuRobo robot_cfg YAML from SSOT.")
    parser.add_argument("--urdf", default=DEFAULT_URDF)
    parser.add_argument("--robot-spec", default=DEFAULT_ROBOT_SPEC)
    parser.add_argument("--scenario", default=DEFAULT_SCENARIO)
    parser.add_argument("--out", default=DEFAULT_OUT)
    parser.add_argument("--verify", action="store_true", help="Run MotionPlanner warmup + plan")
    args = parser.parse_args()

    robot_spec = yaml.safe_load(Path(args.robot_spec).read_text(encoding="utf-8"))
    scenario = yaml.safe_load(Path(args.scenario).read_text(encoding="utf-8"))

    cfg = build_robot_cfg_dict(args.urdf, robot_spec)
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")
    print(f"Wrote cuRobo robot_cfg to {out_path}")

    if args.verify:
        verify_motion_planner(str(out_path), scenario, robot_spec)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
