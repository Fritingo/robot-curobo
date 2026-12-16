#!/usr/bin/env python3
"""L0 read-only preflight check for cuRobo v2 inside rootless mig-podman."""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any


DEFAULT_IMAGE = "localhost/robot-curobo:v2-jazzy"
DEFAULT_FASTRTPS_PROFILE = "/etc/ros/fastdds-localhost.xml"


def _run_probe(cmd: list[str], timeout: int = 5) -> dict[str, Any]:
    """Run a read-only probe command and return structured status."""
    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
        return {
            "ok": proc.returncode == 0,
            "returncode": proc.returncode,
            "stdout": proc.stdout.strip(),
            "stderr": proc.stderr.strip(),
        }
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"ok": False, "returncode": -1, "stdout": "", "stderr": str(exc)}


def collect_preflight() -> dict[str, Any]:
    """Collect L0 read-only environment facts for cuRobo + mig-podman."""
    mig_podman = shutil.which("mig-podman")
    podman = shutil.which("podman")
    nvidia_smi = shutil.which("nvidia-smi")

    cache_root = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache"))
    curobo_cache = Path(os.environ.get("CUROBO_CACHE_DIR", cache_root / "curobo"))
    warp_cache = Path(os.environ.get("WARP_CACHE_DIR", cache_root / "warp"))
    fastdds_profile = os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE", DEFAULT_FASTRTPS_PROFILE)
    isaac_sim_dir = Path(os.environ.get("ISAAC_SIM_PATH", "/opt/isaac-sim"))
    isaac_kit_root = Path(
        os.environ.get("ISAAC_KIT_PORTABLE_ROOT", Path.home() / ".isaac-sim-6.2" / "kit")
    )
    subuid_path = Path("/etc/subuid")
    subuid_empty = (not subuid_path.exists()) or (subuid_path.read_text(encoding="utf-8").strip() == "")

    isaac_sim_exists = isaac_sim_dir.exists()
    isaac_sim_ro = isaac_sim_exists and (not os.access(isaac_sim_dir, os.W_OK))
    kit_root_writable = (
        os.access(isaac_kit_root, os.W_OK)
        if isaac_kit_root.exists()
        else os.access(isaac_kit_root.parent, os.W_OK)
        if isaac_kit_root.parent.exists()
        else os.access(Path.home(), os.W_OK)
    )

    checks: dict[str, Any] = {
        "mig_podman_bin": mig_podman,
        "podman_bin": podman,
        "nvidia_smi_bin": nvidia_smi,
        "rmw_implementation": os.environ.get("RMW_IMPLEMENTATION", ""),
        "ros_domain_id": os.environ.get("ROS_DOMAIN_ID", "0"),
        "fastdds_profile": fastdds_profile,
        "fastdds_profile_exists": bool(fastdds_profile and Path(fastdds_profile).is_file()),
        "curobo_cache_dir": str(curobo_cache),
        "curobo_cache_exists": curobo_cache.exists(),
        "warp_cache_dir": str(warp_cache),
        "warp_cache_exists": warp_cache.exists(),
        "isaac_sim_ro_dir": {
            "path": str(isaac_sim_dir),
            "exists": isaac_sim_exists,
            "read_only": isaac_sim_ro,
        },
        "isaac_kit_portable_root_writable": {
            "path": str(isaac_kit_root),
            "exists": isaac_kit_root.exists(),
            "writable": kit_root_writable,
        },
        "single_uid_mode": subuid_empty,
    }

    if nvidia_smi:
        checks["nvidia_smi"] = _run_probe(
            [nvidia_smi, "--query-gpu=name,memory.total,memory.free", "--format=csv,noheader"]
        )
    else:
        checks["nvidia_smi"] = {"ok": False, "stdout": "", "stderr": "nvidia-smi not found"}

    if mig_podman:
        checks["mig_podman_info"] = _run_probe([mig_podman, "info", "--format", "{{.Host.Security.Rootless}}"])
        storage_probe = _run_probe([mig_podman, "info", "--format", "{{.Store.GraphDriverName}}"])
        checks["storage_driver"] = storage_probe["stdout"] if storage_probe["ok"] else "unknown"
        image_probe = _run_probe([mig_podman, "image", "exists", DEFAULT_IMAGE])
        checks["curobo_image_present"] = image_probe["ok"]
    else:
        checks["mig_podman_info"] = {"ok": False, "stdout": "", "stderr": "mig-podman not found"}
        checks["storage_driver"] = "unknown"
        checks["curobo_image_present"] = False

    issues: list[str] = []
    next_actions: list[str] = []
    if not mig_podman:
        issues.append("mig-podman binary not found in PATH")
        next_actions.append("Ensure mig-podman is installed and on PATH")
    if not nvidia_smi or not checks["nvidia_smi"]["ok"]:
        issues.append("NVIDIA GPU / nvidia-smi unavailable")
        next_actions.append("Verify NVIDIA driver and GPU device access")
    if not checks["fastdds_profile_exists"]:
        issues.append(f"FastDDS profile missing: {fastdds_profile}")
        next_actions.append("Ensure /etc/ros/fastdds-localhost.xml exists or set FASTDDS_DEFAULT_PROFILES_FILE")
    if not checks["curobo_image_present"]:
        issues.append(f"Container image not found: {DEFAULT_IMAGE}")
        next_actions.append("Run curobo_podman_ctl.py build (or load-tar in air-gap mode)")
    if checks["storage_driver"] == "vfs":
        issues.append("Podman storage_driver is vfs (slow single-UID fallback)")
        next_actions.append("Configure native overlayfs or fuse-overlayfs if available")

    ready = bool(mig_podman and nvidia_smi and checks["nvidia_smi"]["ok"])
    return {"ready": ready, "checks": checks, "issues": issues, "next_actions": next_actions}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="L0 read-only preflight for cuRobo v2 in rootless mig-podman."
    )
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--json", action="store_true", help="Output compact JSON (default)")
    group.add_argument("--pretty", action="store_true", help="Output human-readable summary")
    args = parser.parse_args(argv)

    result = collect_preflight()
    if args.pretty:
        print(f"cuRobo Podman Preflight: {'READY' if result['ready'] else 'NOT READY'}")
        for key, val in result["checks"].items():
            print(f"  {key}: {val}")
    else:
        print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
