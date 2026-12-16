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

    def test_validate_curobo_skill_strict(self) -> None:
        validator = SCRIPTS_DIR / "validate_curobo_skill.py"
        demo = SKILL_DIR / "examples" / "curobo_ssot_motion_demo.py"
        proc = subprocess.run(
            [
                sys.executable,
                str(validator),
                "--plugin-dir",
                str(PLUGIN_DIR),
                "--script",
                str(demo),
                "--script",
                str(SCRIPTS_DIR / "curobo_podman_preflight.py"),
                "--script",
                str(SCRIPTS_DIR / "curobo_podman_ctl.py"),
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
        proc = subprocess.run(
            [sys.executable, str(preflight), "--json"],
            capture_output=True,
            text=True,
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
            "isaac_kit_portable_root_writable",
            "storage_driver",
            "single_uid_mode",
            "curobo_image_present",
        ):
            self.assertIn(key, checks)
        if not os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"):
            self.assertEqual(checks["fastdds_profile"], "/etc/ros/fastdds-localhost.xml")

    def test_ctl_dry_run_commands(self) -> None:
        ctl = SCRIPTS_DIR / "curobo_podman_ctl.py"
        for subcmd in (
            ["build"],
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
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn("mig-podman", proc.stdout)
            if subcmd[0] in ("smoke", "build-robot", "run"):
                self.assertIn("/etc/ros/fastdds-localhost.xml", proc.stdout)
                self.assertIn("ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET", proc.stdout)
                self.assertIn("WARP_CACHE_DIR=/root/.cache/warp", proc.stdout)
                self.assertIn("CUROBO_CACHE_DIR=/root/.cache/curobo", proc.stdout)
                self.assertIn("PYTORCH_ALLOC_CONF=expandable_segments:True", proc.stdout)

    def test_validate_isaac_sim_bridge_and_architecture_doc(self) -> None:
        if not VALIDATE_ISAAC_ROS.is_file():
            self.skipTest("validate_isaac_ros.py not found")
        arch_doc = REPO_ROOT / "doc" / "architecture-fixes-and-decisions.md"
        self.assertTrue(arch_doc.is_file(), "doc/architecture-fixes-and-decisions.md missing")
        proc_doc = subprocess.run(
            [sys.executable, str(VALIDATE_ISAAC_ROS), "--report", str(arch_doc)],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc_doc.returncode, 0, proc_doc.stdout + proc_doc.stderr)

        bridge = REPO_ROOT / "examples" / "isaac_sim_curobo_bridge.py"
        if bridge.is_file():
            proc_bridge = subprocess.run(
                [sys.executable, str(VALIDATE_ISAAC_ROS), "--script", str(bridge)],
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
