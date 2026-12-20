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
DEFAULT_REGISTRIES_CONF = "/etc/containers/registries.conf"


def _resolve_cache_dirs() -> tuple[Path, Path]:
    """Resolve host-side cuRobo and Warp cache directories.

    Under robot-infra v3.0 B3 + NAS, ~/.cache is an ephemeral node-local emptyDir (10Gi),
    whereas ~/.local/curobo_cache resides on the persistent NAS PVC (~).
    """
    mode = os.environ.get("CUROBO_CACHE_MODE", "persistent").strip().lower()
    if mode == "ephemeral":
        default_root = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache"))
    else:
        default_root = Path(
            os.environ.get("CUROBO_CACHE_ROOT", Path.home() / ".local" / "curobo_cache")
        )
    curobo_cache = Path(os.environ.get("CUROBO_CACHE_DIR", default_root / "curobo"))
    warp_cache = Path(os.environ.get("WARP_CACHE_DIR", default_root / "warp"))
    return curobo_cache, warp_cache


def _is_ephemeral_cache_path(path: Path) -> bool:
    """Return True if path resides under ephemeral ~/.cache or /tmp."""
    resolved = path.expanduser().resolve(strict=False)
    ephemeral_roots = [
        (Path.home() / ".cache").resolve(strict=False),
        Path("/tmp").resolve(strict=False),
    ]
    for root in ephemeral_roots:
        if resolved == root or root in resolved.parents:
            return True
    return False


def _probe_ro_dir(path: Path) -> dict[str, Any]:
    """Inspect a shared read-only mount directory."""
    exists = path.exists()
    return {
        "path": str(path),
        "exists": exists,
        "read_only": exists and (not os.access(path, os.W_OK)),
    }


def _probe_registries_conf(path: Path) -> dict[str, Any]:
    """Inspect /etc/containers/registries.conf for air-gap registry configuration."""
    exists = path.is_file()
    airgap_configured = False
    if exists:
        try:
            text = path.read_text(encoding="utf-8", errors="replace")
            active_lines = [
                ln.strip() for ln in text.splitlines() if ln.strip() and not ln.strip().startswith("#")
            ]
            joined = "\n".join(active_lines)
            airgap_configured = ("[[registry]]" in joined) or ("insecure = true" in joined)
        except OSError:
            airgap_configured = False
    return {
        "path": str(path),
        "exists": exists,
        "airgap_configured": airgap_configured,
    }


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

    curobo_cache, warp_cache = _resolve_cache_dirs()
    curobo_cache_ephemeral = _is_ephemeral_cache_path(curobo_cache)
    warp_cache_ephemeral = _is_ephemeral_cache_path(warp_cache)
    cache_persistence = "ephemeral" if (curobo_cache_ephemeral or warp_cache_ephemeral) else "persistent"

    outer_fastdds_profile = (
        os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE")
        or os.environ.get("FASTDDS_DEFAULT_PROFILES_FILE")
        or DEFAULT_FASTRTPS_PROFILE
    )
    outer_fastdds_shm_active = (
        os.environ.get("ROS_FASTDDS_PROFILE", "").strip().lower() == "shm"
        or "shm" in Path(outer_fastdds_profile).name.lower()
    )
    fastdds_profile = os.environ.get("CUROBO_FASTDDS_PROFILE", DEFAULT_FASTRTPS_PROFILE)

    isaac_sim_dir = Path(os.environ.get("ISAAC_SIM_PATH", "/opt/isaac-sim"))
    isaac_assets_dir = Path(os.environ.get("ISAAC_ASSETS_RO_DIR", "/opt/isaac-assets"))
    robot_skills_dir = Path(os.environ.get("ROBOT_SKILL_DIR", "/opt/robot-skills"))
    isaac_kit_root = Path(
        os.environ.get("ISAAC_KIT_PORTABLE_ROOT", Path.home() / ".isaac-sim-6.2" / "kit")
    )
    podman_storage_dir = Path.home() / ".local" / "share" / "containers"
    registries_conf = Path(os.environ.get("CONTAINERS_REGISTRIES_CONF", DEFAULT_REGISTRIES_CONF))
    subuid_path = Path("/etc/subuid")
    subuid_empty = (not subuid_path.exists()) or (subuid_path.read_text(encoding="utf-8").strip() == "")

    kit_root_writable = (
        os.access(isaac_kit_root, os.W_OK)
        if isaac_kit_root.exists()
        else os.access(isaac_kit_root.parent, os.W_OK)
        if isaac_kit_root.parent.exists()
        else os.access(Path.home(), os.W_OK)
    )
    podman_storage_writable = (
        os.access(podman_storage_dir, os.W_OK)
        if podman_storage_dir.exists()
        else os.access(podman_storage_dir.parent, os.W_OK)
        if podman_storage_dir.parent.exists()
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
        "outer_fastdds_profile": outer_fastdds_profile,
        "outer_fastdds_shm_active": outer_fastdds_shm_active,
        "curobo_cache_dir": str(curobo_cache),
        "curobo_cache_exists": curobo_cache.exists(),
        "curobo_cache_ephemeral": curobo_cache_ephemeral,
        "warp_cache_dir": str(warp_cache),
        "warp_cache_exists": warp_cache.exists(),
        "warp_cache_ephemeral": warp_cache_ephemeral,
        "cache_persistence": cache_persistence,
        "isaac_sim_ro_dir": _probe_ro_dir(isaac_sim_dir),
        "isaac_assets_ro_dir": _probe_ro_dir(isaac_assets_dir),
        "robot_skills_ro_dir": _probe_ro_dir(robot_skills_dir),
        "isaac_kit_portable_root_writable": {
            "path": str(isaac_kit_root),
            "exists": isaac_kit_root.exists(),
            "writable": kit_root_writable,
        },
        "podman_storage_dir": {
            "path": str(podman_storage_dir),
            "exists": podman_storage_dir.exists(),
            "writable": podman_storage_writable,
        },
        "registries_conf": _probe_registries_conf(registries_conf),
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
        next_actions.append("Ensure /etc/ros/fastdds-localhost.xml exists or set CUROBO_FASTDDS_PROFILE")
    if outer_fastdds_shm_active:
        issues.append(
            "Outer Pod has FastDDS SHM active; outer<->inner mig-podman traffic MUST use /etc/ros/fastdds-localhost.xml (UDPv4-only)"
        )
        next_actions.append(
            "Keep inner mig-podman on /etc/ros/fastdds-localhost.xml (enforced by curobo_podman_ctl.py) and launch outer bridge nodes with ROS_FASTDDS_PROFILE=localhost unless MIG_PODMAN_SHARE_IPC=1"
        )
    if cache_persistence == "ephemeral":
        issues.append(
            "cuRobo/Warp JIT cache points to ephemeral ~/.cache or /tmp (wiped on Pod restart under robot-infra v3.0 B3 + NAS)"
        )
        next_actions.append(
            "Use persistent NAS path ~/.local/curobo_cache/{warp,curobo} (default) or set WARP_CACHE_DIR and CUROBO_CACHE_DIR to persistent storage"
        )
    if not checks["curobo_image_present"]:
        issues.append(f"Container image not found: {DEFAULT_IMAGE}")
        next_actions.append("Run curobo_podman_ctl.py build (or load-tar / pull from air-gap registry)")
    if checks["storage_driver"] == "vfs":
        issues.append("Podman storage_driver is vfs (slow single-UID fallback)")
        next_actions.append(
            "Mount a node-local robot-local-path PVC (default, 60Gi ext4/xfs) or legacy B3 emptyDir at ~/.local/share/containers for native overlay (never NFS)"
        )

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
