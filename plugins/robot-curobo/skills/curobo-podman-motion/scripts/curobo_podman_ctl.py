#!/usr/bin/env python3
"""Stdlib-only CLI wrapping mig-podman for cuRobo v2 inside robot-infra."""

from __future__ import annotations

import argparse
import os
import shlex
import subprocess
import sys
from pathlib import Path

DEFAULT_IMAGE = "localhost/robot-curobo:v2-jazzy"
DEFAULT_FASTRTPS_PROFILE = "/etc/ros/fastdds-localhost.xml"


def _cache_dirs() -> tuple[Path, Path]:
    """Return host-side cuRobo and Warp cache directories.

    Under robot-infra v3.0 B3 + NAS, ~/.cache is an ephemeral node-local emptyDir (10Gi),
    whereas ~/.local/curobo_cache resides on the persistent NAS PVC (~).
    Explicit CUROBO_CACHE_DIR / WARP_CACHE_DIR take precedence; set CUROBO_CACHE_MODE=ephemeral
    to opt into XDG_CACHE_HOME (~/.cache).
    """
    mode = os.environ.get("CUROBO_CACHE_MODE", "persistent").strip().lower()
    if mode == "ephemeral":
        cache_root = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache"))
    else:
        cache_root = Path(
            os.environ.get("CUROBO_CACHE_ROOT", Path.home() / ".local" / "curobo_cache")
        )
    curobo_cache = Path(os.environ.get("CUROBO_CACHE_DIR", cache_root / "curobo"))
    warp_cache = Path(os.environ.get("WARP_CACHE_DIR", cache_root / "warp"))
    return curobo_cache, warp_cache


def _ensure_cache_dirs() -> None:
    """Create host-side cuRobo and Warp cache directories if missing."""
    for cache_dir in _cache_dirs():
        cache_dir.mkdir(parents=True, exist_ok=True)


def _cache_mounts() -> list[str]:
    """Return persistent Warp and cuRobo JIT cache volume flags."""
    curobo_cache, warp_cache = _cache_dirs()
    return [
        "-v",
        f"{curobo_cache}:/root/.cache/curobo:rw",
        "-v",
        f"{warp_cache}:/root/.cache/warp:rw",
    ]


def _inner_fastdds_profile() -> str:
    """Resolve inner mig-podman FastDDS profile, preventing outer SHM leakage."""
    explicit = os.environ.get("CUROBO_FASTDDS_PROFILE", "").strip()
    if explicit:
        return explicit
    outer = os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE", "").strip()
    if outer and "shm" not in Path(outer).name.lower():
        return outer
    return DEFAULT_FASTRTPS_PROFILE


def _fastdds_env_flags() -> list[str]:
    """Return ROS 2 Jazzy FastDDS 127.0.0.1 UDPv4-only and runtime env flags."""
    profile = _inner_fastdds_profile()
    domain_id = os.environ.get("ROS_DOMAIN_ID", "0")
    discovery_range = os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET")
    alloc_conf = os.environ.get("PYTORCH_ALLOC_CONF", "expandable_segments:True")
    flags: list[str] = []
    if profile != DEFAULT_FASTRTPS_PROFILE and Path(profile).is_file():
        flags.extend(["-v", f"{profile}:{profile}:ro"])
    flags.extend(
        [
            "-e",
            "RMW_IMPLEMENTATION=rmw_fastrtps_cpp",
            "-e",
            f"ROS_DOMAIN_ID={domain_id}",
            "-e",
            f"ROS_AUTOMATIC_DISCOVERY_RANGE={discovery_range}",
            "-e",
            f"FASTRTPS_DEFAULT_PROFILES_FILE={profile}",
            "-e",
            f"FASTDDS_DEFAULT_PROFILES_FILE={profile}",
            "-e",
            "WARP_CACHE_DIR=/root/.cache/warp",
            "-e",
            "CUROBO_CACHE_DIR=/root/.cache/curobo",
            "-e",
            f"PYTORCH_ALLOC_CONF={alloc_conf}",
        ]
    )
    return flags


def _base_run_cmd(image: str, workdir: str | None = None) -> list[str]:
    """Build the base mig-podman run command with host networking and caches."""
    cmd = [
        "mig-podman",
        "run",
        "--rm",
        "--network=host",
        "--security-opt",
        "label=disable",
        *_cache_mounts(),
        *_fastdds_env_flags(),
    ]
    if workdir:
        cmd.extend(["-v", f"{workdir}:/workspace/work:rw", "-w", "/workspace/work"])
    cmd.append(image)
    return cmd


def build_command(args: argparse.Namespace) -> list[str]:
    """Construct the mig-podman command for the requested subcommand."""
    if args.command == "build":
        cmd = [
            "mig-podman",
            "build",
            "--network=host",
        ]
        if getattr(args, "base_image", None):
            cmd.extend(["--build-arg", f"BASE_IMAGE={args.base_image}"])
        for build_arg in getattr(args, "build_arg", None) or []:
            cmd.extend(["--build-arg", build_arg])
        cmd.extend(
            [
                "-t",
                args.image,
                "-f",
                args.dockerfile,
                args.context,
            ]
        )
        return cmd
    if args.command == "smoke":
        py_cmd = (
            "import torch, warp, rclpy, curobo; "
            "from curobo.motion_planner import MotionPlanner; "
            "assert torch.cuda.is_available(), 'CUDA unavailable'; "
            "assert warp.is_cuda_available(), 'Warp CUDA unavailable'; "
            "print('SMOKE_OK', torch.__version__, warp.__version__)"
        )
        return [*_base_run_cmd(args.image), "python3", "-c", py_cmd]
    if args.command == "build-robot":
        return [
            *_base_run_cmd(args.image, args.workdir),
            "python3",
            args.script,
            "--urdf",
            args.urdf,
            "--output",
            args.output,
        ]
    if args.command == "run":
        extra = list(args.extra_args or [])
        return [*_base_run_cmd(args.image, args.workdir), "python3", args.script, *extra]
    if args.command == "save-tar":
        return ["mig-podman", "save", "-o", args.output, args.image]
    if args.command == "load-tar":
        return ["mig-podman", "load", "-i", args.input]
    raise ValueError(f"Unknown command: {args.command}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Control cuRobo v2 rootless Podman (mig-podman) workflows."
    )
    parser.add_argument("--dry-run", action="store_true", help="Print command without executing")
    sub = parser.add_subparsers(dest="command", required=True)

    p_build = sub.add_parser("build", help="Build cuRobo v2 image with mig-podman")
    p_build.add_argument("--image", default=DEFAULT_IMAGE)
    p_build.add_argument("--dockerfile", default="docker/Dockerfile.curobo")
    p_build.add_argument("--context", default=".")
    p_build.add_argument(
        "--base-image",
        default=None,
        help="Optional air-gap BASE_IMAGE override (e.g. registry.internal:5000/osrf/ros:jazzy-ros-base)",
    )
    p_build.add_argument(
        "--build-arg",
        action="append",
        default=[],
        help="Additional --build-arg KEY=VAL forwarded to mig-podman build (repeatable)",
    )

    p_smoke = sub.add_parser("smoke", help="Run L2 GPU/Warp/cuRobo/rclpy smoke test")
    p_smoke.add_argument("--image", default=DEFAULT_IMAGE)

    p_robot = sub.add_parser("build-robot", help="Generate cuRobo robot YAML from URDF")
    p_robot.add_argument("--image", default=DEFAULT_IMAGE)
    p_robot.add_argument("--workdir", default=".")
    p_robot.add_argument("--script", default="scripts/build_curobo_robot_cfg.py")
    p_robot.add_argument("--urdf", required=True)
    p_robot.add_argument("--output", required=True)

    p_run = sub.add_parser("run", help="Run a Python script inside mig-podman")
    p_run.add_argument("--image", default=DEFAULT_IMAGE)
    p_run.add_argument("--workdir", default=".")
    p_run.add_argument("--script", required=True)
    p_run.add_argument("extra_args", nargs=argparse.REMAINDER)

    p_save = sub.add_parser("save-tar", help="Export OCI tar bundle for air-gap transfer")
    p_save.add_argument("--image", default=DEFAULT_IMAGE)
    p_save.add_argument("--output", required=True)

    p_load = sub.add_parser("load-tar", help="Import OCI tar bundle in air-gap environment")
    p_load.add_argument("--input", required=True)

    args = parser.parse_args(argv)
    cmd = build_command(args)
    if args.dry_run:
        print(shlex.join(cmd))
        return 0
    if args.command in {"smoke", "build-robot", "run"}:
        _ensure_cache_dirs()
    proc = subprocess.run(cmd, check=False)
    return proc.returncode


if __name__ == "__main__":
    sys.exit(main())
