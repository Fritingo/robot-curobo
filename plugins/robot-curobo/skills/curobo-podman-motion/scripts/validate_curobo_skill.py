#!/usr/bin/env python3
"""L0-L1 static QA validator for robot-curobo plugin, scripts, Dockerfiles, and reports."""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Any

HARDCODED_HOME_RE = re.compile(r"/(?:home|Users)/[A-Za-z0-9_.-]+/")
PRIVATE_IP_RE = re.compile(
    r"\b(?:10\.\d{1,3}\.\d{1,3}\.\d{1,3}|192\.168\.\d{1,3}\.\d{1,3}|172\.(?:1[6-9]|2\d|3[01])\.\d{1,3}\.\d{1,3})\b"
)
CLOUD_URL_RE = re.compile(r"\b(?:s3|omniverse)://", re.IGNORECASE)
DEPRECATED_V1_RE = re.compile(r"\b(?:from|import)\s+curobo\.wrap\b")


def _scan_text_hygiene(text: str, label: str, errors: list[str]) -> None:
    """Check for hardcoded home paths, private IPs, and cloud URLs."""
    if HARDCODED_HOME_RE.search(text):
        errors.append(f"{label}: contains hardcoded /home/<user>/ or /Users/<user>/ path")
    if PRIVATE_IP_RE.search(text):
        errors.append(f"{label}: contains hardcoded private IP address")
    if CLOUD_URL_RE.search(text):
        errors.append(f"{label}: contains s3:// or omniverse:// URL")


def validate_script(path: Path) -> tuple[list[str], list[str]]:
    """Validate a cuRobo Python script."""
    errors: list[str] = []
    warnings: list[str] = []
    if not path.is_file():
        return [f"Script not found: {path}"], warnings
    text = path.read_text(encoding="utf-8")
    _scan_text_hygiene(text, str(path), errors)
    if DEPRECATED_V1_RE.search(text):
        errors.append(f"{path}: imports deprecated cuRobo v1 curobo.wrap")
    if ("MotionPlanner(" in text or "MotionPlanner.from_" in text) and "warmup(" not in text:
        warnings.append(f"{path}: uses MotionPlanner without calling warmup()")
    return errors, warnings


def validate_dockerfile(path: Path) -> tuple[list[str], list[str]]:
    """Validate a Dockerfile for rootless Podman compatibility."""
    errors: list[str] = []
    warnings: list[str] = []
    if not path.is_file():
        return [f"Dockerfile not found: {path}"], warnings
    text = path.read_text(encoding="utf-8")
    _scan_text_hygiene(text, str(path), errors)
    if "apt-get" in text and "APT::Sandbox::User" not in text:
        errors.append(f"{path}: uses apt-get without APT::Sandbox::User=\"root\";")
    return errors, warnings


def validate_report(path: Path) -> tuple[list[str], list[str]]:
    """Validate a Markdown report for hygiene."""
    errors: list[str] = []
    warnings: list[str] = []
    if not path.is_file():
        return [f"Report not found: {path}"], warnings
    text = path.read_text(encoding="utf-8")
    _scan_text_hygiene(text, str(path), errors)
    return errors, warnings


def validate_plugin_dir(plugin_dir: Path) -> tuple[list[str], list[str]]:
    """Validate Antigravity plugin structure and curobo-podman-motion skill."""
    errors: list[str] = []
    warnings: list[str] = []
    pjson = plugin_dir / "plugin.json"
    if not pjson.is_file():
        errors.append(f"Missing plugin.json in {plugin_dir}")
    else:
        try:
            data = json.loads(pjson.read_text(encoding="utf-8"))
            if not isinstance(data.get("name"), str) or not re.fullmatch(r"[a-z0-9-]+", data["name"]):
                errors.append("plugin.json: name must be lowercase kebab-case")
            if len(data.get("suggestedPrompts", [])) > 3:
                errors.append("plugin.json: suggestedPrompts must have <= 3 items")
        except json.JSONDecodeError as exc:
            errors.append(f"plugin.json: invalid JSON ({exc})")

    agents_md = plugin_dir / "rules" / "AGENTS.md"
    if agents_md.is_file():
        agents_text = agents_md.read_text(encoding="utf-8")
        if agents_text.lstrip().startswith("---"):
            errors.append("rules/AGENTS.md: must NOT have YAML frontmatter")
        _scan_text_hygiene(agents_text, str(agents_md), errors)

    skill_md = plugin_dir / "skills" / "curobo-podman-motion" / "SKILL.md"
    if not skill_md.is_file():
        errors.append(f"Missing SKILL.md at {skill_md}")
    else:
        raw = skill_md.read_bytes()
        lines = skill_md.read_text(encoding="utf-8").splitlines()
        if len(lines) > 220:
            errors.append(f"SKILL.md exceeds 220 lines ({len(lines)})")
        if len(raw) > 12000:
            errors.append(f"SKILL.md exceeds 12,000 bytes ({len(raw)})")
        _scan_text_hygiene(skill_md.read_text(encoding="utf-8"), str(skill_md), errors)

    return errors, warnings


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Static QA gate for robot-curobo deliverables.")
    parser.add_argument("--plugin-dir", type=Path, help="Plugin directory to validate")
    parser.add_argument("--dockerfile", type=Path, action="append", default=[], help="Dockerfile to check")
    parser.add_argument("--script", type=Path, action="append", default=[], help="Python script to check")
    parser.add_argument("--image", type=Path, action="append", default=[], help="Image path (existence check)")
    parser.add_argument("--report", type=Path, action="append", default=[], help="Markdown report to check")
    parser.add_argument("--strict", action="store_true", help="Treat warnings as failures")
    parser.add_argument("--json", action="store_true", help="Output JSON")
    args = parser.parse_args(argv)

    errors: list[str] = []
    warnings: list[str] = []

    if args.plugin_dir:
        e, w = validate_plugin_dir(args.plugin_dir)
        errors.extend(e)
        warnings.extend(w)
    for df in args.dockerfile:
        e, w = validate_dockerfile(df)
        errors.extend(e)
        warnings.extend(w)
    for sc in args.script:
        e, w = validate_script(sc)
        errors.extend(e)
        warnings.extend(w)
    for img in args.image:
        if not img.is_file():
            errors.append(f"Image file not found: {img}")
    for rep in args.report:
        e, w = validate_report(rep)
        errors.extend(e)
        warnings.extend(w)

    passed = len(errors) == 0 and (not args.strict or len(warnings) == 0)
    payload: dict[str, Any] = {"ok": passed, "errors": errors, "warnings": warnings}
    if args.json:
        print(json.dumps(payload, indent=2))
    else:
        status = "PASS" if passed else "FAIL"
        print(f"validate_curobo_skill: {status} (errors={len(errors)}, warnings={len(warnings)})")
        for err in errors:
            print(f"  ERROR: {err}")
        for warn in warnings:
            print(f"  WARN: {warn}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
