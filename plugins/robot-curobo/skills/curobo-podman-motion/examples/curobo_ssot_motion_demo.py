#!/usr/bin/env python3
"""Reference cuRobo v2 SSOT motion planning demo (runs inside mig-podman)."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path


def run_demo(robot_cfg: Path, dry_run: bool = False) -> int:
    """Initialize cuRobo v2 MotionPlanner, call warmup(), and plan a wxyz goal."""
    if dry_run:
        print(f"[dry-run] Would load SSOT robot config: {robot_cfg}")
        print("[dry-run] Would call MotionPlanner.warmup() and plan wxyz goal [1, 0, 0, 0]")
        return 0

    import torch
    from curobo.motion_planner import MotionPlanner
    from curobo.types import Pose

    if not torch.cuda.is_available():
        print("ERROR: CUDA is required for cuRobo v2 MotionPlanner.", file=sys.stderr)
        return 1

    planner = MotionPlanner.from_robot_config(str(robot_cfg))
    planner.warmup()

    # cuRobo v2 Pose uses wxyz quaternion order: [qw, qx, qy, qz]
    goal_pose = Pose.from_list([0.45, 0.0, 0.35, 1.0, 0.0, 0.0, 0.0])
    result = planner.plan_pose(goal_pose)
    print(f"Plan success: {getattr(result, 'success', True)}")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="cuRobo v2 SSOT motion planning demo.")
    parser.add_argument("--robot-cfg", type=Path, required=True, help="Path to cuRobo robot YAML")
    parser.add_argument("--dry-run", action="store_true", help="Validate arguments without GPU")
    args = parser.parse_args(argv)
    return run_demo(args.robot_cfg, dry_run=args.dry_run)


if __name__ == "__main__":
    sys.exit(main())
