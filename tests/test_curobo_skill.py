"""Stdlib unit tests for robot-curobo plugin, skill, scripts, and merge workflow."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
PLUGIN_DIR = REPO_ROOT / "plugins" / "robot-curobo"
SKILL_DIR = PLUGIN_DIR / "skills" / "curobo-podman-motion"
SCRIPTS_DIR = SKILL_DIR / "scripts"
ROBOT_SKILL_ROOT = Path(os.environ.get("ROBOT_SKILL_DIR", REPO_ROOT.parent / "robot-skill"))
ROBOT_INFRA_PLUGIN = ROBOT_SKILL_ROOT / "plugins" / "robot-infra"
VALIDATE_ISAAC_ROS = (
    ROBOT_INFRA_PLUGIN / "skills" / "robot-infra-orchestrator" / "scripts" / "validate_isaac_ros.py"
)


class TestRobotCuroboSkill(unittest.TestCase):
    def test_skill_md_size_and_frontmatter(self) -> None:
        skill_md = SKILL_DIR / "SKILL.md"
        self.assertTrue(skill_md.is_file())
        raw = skill_md.read_bytes()
        text = skill_md.read_text(encoding="utf-8")
        lines = text.splitlines()
        self.assertLessEqual(len(lines), 220)
        self.assertLessEqual(len(raw), 12000)
        self.assertTrue(text.startswith("---\n"))
        self.assertIn("name: curobo-podman-motion", text)

    def test_plugin_version_is_1_2_0(self) -> None:
        manifest = json.loads((PLUGIN_DIR / "plugin.json").read_text(encoding="utf-8"))
        self.assertEqual(manifest.get("version"), "1.2.0")
        bundle = (REPO_ROOT / "Dockerfile.bundle").read_text(encoding="utf-8")
        self.assertIn("v1.2.0", bundle)

    def test_validate_curobo_skill_strict(self) -> None:
        validator = SCRIPTS_DIR / "validate_curobo_skill.py"
        demo = SKILL_DIR / "examples" / "curobo_ssot_motion_demo.py"
        proc = subprocess.run(
            [
                sys.executable,
                str(validator),
                "--plugin-dir",
                str(PLUGIN_DIR),
                "--dockerfile",
                str(REPO_ROOT / "docker" / "Dockerfile.curobo"),
                "--script",
                str(demo),
                "--script",
                str(SCRIPTS_DIR / "curobo_podman_preflight.py"),
                "--script",
                str(SCRIPTS_DIR / "curobo_podman_ctl.py"),
                "--report",
                str(REPO_ROOT / "doc" / "architecture-fixes-and-decisions.md"),
                "--report",
                str(REPO_ROOT / "doc" / "e2e-curobo-verification-report.md"),
                "--strict",
                "--json",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        data = json.loads(proc.stdout)
        self.assertTrue(data["ok"])
        self.assertEqual(data["errors"], [])
        self.assertEqual(data["warnings"], [])

    def test_validate_isaac_ros_plugin_strict(self) -> None:
        if not VALIDATE_ISAAC_ROS.is_file():
            self.skipTest("validate_isaac_ros.py not found")
        proc = subprocess.run(
            [
                sys.executable,
                str(VALIDATE_ISAAC_ROS),
                "--plugin-dir",
                str(PLUGIN_DIR),
                "--strict",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    def test_preflight_json(self) -> None:
        preflight = SCRIPTS_DIR / "curobo_podman_preflight.py"
        env = os.environ.copy()
        for key in (
            "CUROBO_CACHE_DIR",
            "WARP_CACHE_DIR",
            "CUROBO_CACHE_ROOT",
            "CUROBO_CACHE_MODE",
            "ROS_FASTDDS_PROFILE",
            "FASTRTPS_DEFAULT_PROFILES_FILE",
            "FASTDDS_DEFAULT_PROFILES_FILE",
            "CUROBO_FASTDDS_PROFILE",
        ):
            env.pop(key, None)
        proc = subprocess.run(
            [sys.executable, str(preflight), "--json"],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        data = json.loads(proc.stdout)
        self.assertIn("ready", data)
        self.assertIn("checks", data)
        self.assertIn("issues", data)
        self.assertIn("next_actions", data)
        checks = data["checks"]
        for key in (
            "isaac_sim_ro_dir",
            "isaac_assets_ro_dir",
            "robot_skills_ro_dir",
            "isaac_kit_portable_root_writable",
            "podman_storage_dir",
            "registries_conf",
            "storage_driver",
            "single_uid_mode",
            "curobo_image_present",
            "cache_persistence",
            "outer_fastdds_shm_active",
        ):
            self.assertIn(key, checks)
        self.assertEqual(checks["fastdds_profile"], "/etc/ros/fastdds-localhost.xml")
        self.assertEqual(checks["cache_persistence"], "persistent")
        self.assertTrue(checks["curobo_cache_dir"].endswith(os.path.join(".local", "curobo_cache", "curobo")))
        self.assertTrue(checks["warp_cache_dir"].endswith(os.path.join(".local", "curobo_cache", "warp")))
        self.assertFalse(checks["curobo_cache_ephemeral"])
        self.assertFalse(checks["warp_cache_ephemeral"])
        self.assertFalse(checks["outer_fastdds_shm_active"])

    def test_preflight_warns_on_ephemeral_cache_and_outer_shm(self) -> None:
        preflight = SCRIPTS_DIR / "curobo_podman_preflight.py"
        env = os.environ.copy()
        env["CUROBO_CACHE_MODE"] = "ephemeral"
        env["ROS_FASTDDS_PROFILE"] = "shm"
        env["FASTRTPS_DEFAULT_PROFILES_FILE"] = "/etc/ros/fastdds-shm.xml"
        env.pop("CUROBO_CACHE_DIR", None)
        env.pop("WARP_CACHE_DIR", None)
        proc = subprocess.run(
            [sys.executable, str(preflight), "--json"],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        data = json.loads(proc.stdout)
        checks = data["checks"]
        self.assertEqual(checks["cache_persistence"], "ephemeral")
        self.assertTrue(checks["curobo_cache_ephemeral"])
        self.assertTrue(checks["warp_cache_ephemeral"])
        self.assertTrue(checks["outer_fastdds_shm_active"])
        self.assertEqual(checks["fastdds_profile"], "/etc/ros/fastdds-localhost.xml")
        self.assertTrue(any("ephemeral" in msg for msg in data["issues"]))
        self.assertTrue(any("FastDDS SHM" in msg for msg in data["issues"]))

    def test_ctl_dry_run_commands(self) -> None:
        ctl = SCRIPTS_DIR / "curobo_podman_ctl.py"
        env = os.environ.copy()
        env["ROS_FASTDDS_PROFILE"] = "shm"
        env["FASTRTPS_DEFAULT_PROFILES_FILE"] = "/etc/ros/fastdds-shm.xml"
        env["FASTDDS_DEFAULT_PROFILES_FILE"] = "/etc/ros/fastdds-shm.xml"
        env.pop("CUROBO_CACHE_DIR", None)
        env.pop("WARP_CACHE_DIR", None)
        env.pop("CUROBO_CACHE_MODE", None)
        env.pop("CUROBO_FASTDDS_PROFILE", None)
        for subcmd in (
            ["build", "--base-image", "registry.internal:5000/osrf/ros:jazzy-ros-base"],
            ["smoke"],
            ["build-robot", "--urdf", "robot.urdf", "--output", "out.yml"],
            ["run", "--script", "demo.py"],
            ["save-tar", "--output", "out.tar"],
            ["load-tar", "--input", "out.tar"],
        ):
            proc = subprocess.run(
                [sys.executable, str(ctl), "--dry-run", *subcmd],
                capture_output=True,
                text=True,
                env=env,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn("mig-podman", proc.stdout)
            if subcmd[0] == "build":
                self.assertIn("BASE_IMAGE=registry.internal:5000/osrf/ros:jazzy-ros-base", proc.stdout)
            if subcmd[0] in ("smoke", "build-robot", "run"):
                # Must never leak outer fastdds-shm.xml into inner mig-podman
                self.assertNotIn("fastdds-shm.xml", proc.stdout)
                self.assertIn("FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml", proc.stdout)
                self.assertIn("FASTDDS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml", proc.stdout)
                self.assertIn("ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET", proc.stdout)
                self.assertIn("WARP_CACHE_DIR=/root/.cache/warp", proc.stdout)
                self.assertIn("CUROBO_CACHE_DIR=/root/.cache/curobo", proc.stdout)
                self.assertIn(os.path.join(".local", "curobo_cache", "curobo"), proc.stdout)
                self.assertIn(os.path.join(".local", "curobo_cache", "warp"), proc.stdout)
                self.assertIn("PYTORCH_ALLOC_CONF=expandable_segments:True", proc.stdout)

    def test_ctl_explicit_cache_overrides(self) -> None:
        ctl = SCRIPTS_DIR / "curobo_podman_ctl.py"
        env = os.environ.copy()
        env["CUROBO_CACHE_DIR"] = "/tmp/custom_curobo_cache"
        env["WARP_CACHE_DIR"] = "/tmp/custom_warp_cache"
        proc = subprocess.run(
            [sys.executable, str(ctl), "--dry-run", "smoke"],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("/tmp/custom_curobo_cache:/root/.cache/curobo:rw", proc.stdout)
        self.assertIn("/tmp/custom_warp_cache:/root/.cache/warp:rw", proc.stdout)

    def test_shell_scripts_syntax(self) -> None:
        shell_scripts = [
            REPO_ROOT / "install.sh",
            REPO_ROOT / "scripts" / "merge_into_robot_skill.sh",
            REPO_ROOT / "docker" / "entrypoint_curobo.sh",
            REPO_ROOT / "examples" / "e2e_custom_arm_curobo" / "scripts" / "run_e2e_curobo.sh",
        ]
        for script in shell_scripts:
            self.assertTrue(script.is_file(), f"Missing shell script: {script}")
            proc = subprocess.run(
                ["bash", "-n", str(script)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, f"{script}: {proc.stderr}")

    def test_validate_isaac_sim_bridge_and_architecture_doc(self) -> None:
        if not VALIDATE_ISAAC_ROS.is_file():
            self.skipTest("validate_isaac_ros.py not found")
        arch_doc = REPO_ROOT / "doc" / "architecture-fixes-and-decisions.md"
        self.assertTrue(arch_doc.is_file(), "doc/architecture-fixes-and-decisions.md missing")
        proc_doc = subprocess.run(
            [sys.executable, str(VALIDATE_ISAAC_ROS), "--report", str(arch_doc), "--strict"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc_doc.returncode, 0, proc_doc.stdout + proc_doc.stderr)

        bridge = REPO_ROOT / "examples" / "e2e_custom_arm_curobo" / "scripts" / "isaac_sim_curobo_bridge.py"
        self.assertTrue(bridge.is_file(), "isaac_sim_curobo_bridge.py missing")
        proc_bridge = subprocess.run(
            [sys.executable, str(VALIDATE_ISAAC_ROS), "--script", str(bridge), "--strict"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc_bridge.returncode, 0, proc_bridge.stdout + proc_bridge.stderr)

    def test_merge_into_robot_skill_temp_copy(self) -> None:
        if not ROBOT_INFRA_PLUGIN.is_dir() or not VALIDATE_ISAAC_ROS.is_file():
            self.skipTest("robot-skill/plugins/robot-infra not found")
        merge_script = REPO_ROOT / "scripts" / "merge_into_robot_skill.sh"
        with tempfile.TemporaryDirectory() as tmpdir:
            target = Path(tmpdir) / "robot-infra"
            shutil.copytree(ROBOT_INFRA_PLUGIN, target)
            proc = subprocess.run(
                ["bash", str(merge_script), "--target-dir", str(target)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertTrue((target / "skills" / "curobo-podman-motion" / "SKILL.md").is_file())

            # Validate merged plugin with validate_isaac_ros.py --strict
            val_proc = subprocess.run(
                [
                    sys.executable,
                    str(VALIDATE_ISAAC_ROS),
                    "--plugin-dir",
                    str(target),
                    "--strict",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(val_proc.returncode, 0, val_proc.stdout + val_proc.stderr)


if __name__ == "__main__":
    unittest.main()
