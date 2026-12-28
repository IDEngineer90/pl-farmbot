#!/usr/bin/env python3
"""Build role-filtered Hermes plugin copies without changing robot handlers.

Dry run by default. Stop the target Hermes process before applying.
"""
import argparse
import os
from pathlib import Path
import re
import shutil
import tempfile

from agent_tool_roles import PLUGIN_NAMES, ROLES

ROOT = Path(__file__).resolve().parent
TOOL_HEADER = re.compile(r"^provides_tools:\s*(?:\[\])?\s*$")
TOOL_ITEM = re.compile(r"^  - ([A-Za-z_][A-Za-z_0-9]*)(?:\s*(?:#.*)?)?$")
PROFILE = re.compile(r"^[a-zA-Z0-9][a-zA-Z0-9_-]*$")

def manifest_tools(text):
    lines = text.splitlines()
    starts = [i for i, line in enumerate(lines) if TOOL_HEADER.fullmatch(line)]
    if len(starts) != 1:
        raise ValueError("Expected exactly one provides_tools block")
    start = starts[0]
    end = start + 1
    names = []
    while end < len(lines) and (match := TOOL_ITEM.fullmatch(lines[end])):
        names.append(match.group(1))
        end += 1
    if len(names) != len(set(names)):
        raise ValueError("duplicate manifest names")
    return lines, start, end, tuple(names)

def filtered_manifest(text, allowed):
    lines, start, end, available = manifest_tools(text)
    missing = set(allowed) - set(available)
    if missing:
        raise ValueError("Unknown manifest tools: " + ", ".join(sorted(missing)))
    replacement = ["provides_tools:"] + ["  - " + name for name in available if name in allowed]
    return "\n".join(lines[:start] + replacement + lines[end:]) + "\n"

def validate_roles(root=ROOT):
    for role, selection in ROLES.items():
        seen = set()
        for plugin, allowed in selection.items():
            if plugin not in PLUGIN_NAMES or len(allowed) != len(set(allowed)):
                raise ValueError(f"Invalid role {role}/{plugin}")
            if seen.intersection(allowed):
                raise ValueError(f"Duplicate tool across plugins: {role}")
            seen.update(allowed)
            text = (root / "hermes_plugin" / plugin / "plugin.yaml").read_text()
            filtered_manifest(text, allowed)

def build_packages(stage, role, root=ROOT):
    """Stage self-contained plugin packages. Unused plugins are inert shadows."""
    validate_roles(root)
    selection = ROLES[role]
    for plugin in PLUGIN_NAMES:
        src = root / "hermes_plugin" / plugin
        dest = stage / plugin
        allowed = selection.get(plugin, ())
        if not allowed:
            dest.mkdir()
            (dest / "__init__.py").write_text("def register(ctx):\n    pass\n")
            (dest / "plugin.yaml").write_text(
                f"name: {plugin}\nversion: 0.1.0\n"
                "description: Inactive in this agent role.\n"
                "provides_tools: []\nrequires_env: []\npython_dependencies: []\n"
            )
            continue
        shutil.copytree(src, dest, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        manifest = dest / "plugin.yaml"
        manifest.write_text(filtered_manifest(manifest.read_text(), allowed))
        # Keep the original module identity (relative imports and maintenance
        # integrations still work). Override only its register entry point.
        entry = dest / "__init__.py"
        with entry.open("a", encoding="utf-8") as f:
            f.write(
                "\n\n# Generated agent role registration filter.\n"
                "from ._agent_tool_filter import FilteredRegistration as _RoleFilter\n"
                "_original_register = register\n"
                f"_allowed_agent_tools = {tuple(allowed)!r}\n"
                "def register(ctx):\n"
                "    filtered = _RoleFilter(ctx, _allowed_agent_tools)\n"
                "    _original_register(filtered)\n"
                "    filtered.publish()\n"
            )
        shutil.copyfile(root / "agent_tool_filter.py", dest / "_agent_tool_filter.py")

def apply_role(home, role, root=ROOT):
    if not home.is_dir():
        raise ValueError(f"Hermes profile not found: {home}")
    plugins = home / "plugins"
    if plugins.is_symlink():
        raise ValueError("Refusing to replace a shared/symlinked plugins directory")
    plugins.mkdir(exist_ok=True)
    backup = Path(tempfile.mkdtemp(prefix="robot-plugin-backup-", dir=home))
    changed = []
    moved = []
    try:
        with tempfile.TemporaryDirectory(prefix="robot-plugin-stage-", dir=home) as tmp:
            stage = Path(tmp)
            build_packages(stage, role, root)
            try:
                for plugin in PLUGIN_NAMES:
                    active = plugins / plugin
                    if active.exists() or active.is_symlink():
                        os.replace(active, backup / plugin)
                        moved.append(plugin)
                    os.replace(stage / plugin, active)
                    changed.append(plugin)
            except BaseException:
                for plugin in reversed(changed):
                    shutil.rmtree(plugins / plugin)
                for plugin in reversed(moved):
                    os.replace(backup / plugin, plugins / plugin)
                raise
    except BaseException:
        if not any(backup.iterdir()):
            backup.rmdir()
        raise
    return backup

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--profile", default="default")
    p.add_argument("--role", choices=sorted(ROLES), required=True)
    p.add_argument("--hermes-root", type=Path, default=Path.home() / ".hermes")
    p.add_argument("--apply", action="store_true", help="Replace packages; stop Hermes first")
    args = p.parse_args()
    if not PROFILE.fullmatch(args.profile):
        p.error("invalid profile name")
    home = args.hermes_root.expanduser() if args.profile == "default" else args.hermes_root.expanduser() / "profiles" / args.profile
    validate_roles()
    selection = ROLES[args.role]
    print(f"Profile: {args.profile}  Role: {args.role}  Directory: {home}")
    for plugin, allowed in selection.items():
        print(f"{plugin}: {len(allowed)}")
        for name in allowed:
            print("  " + name)
    print(f"Total scoped robot tools: {sum(map(len, selection.values()))}")
    if not args.apply:
        print("Preview only. Stop the target Hermes process before using --apply.")
        return
    backup = apply_role(home, args.role)
    print(f"Backup: {backup}")
    print("Enable the selected plugins if not already enabled:")
    for plugin in selection:
        print(f"hermes -p {args.profile} plugins enable {plugin}")
    print(f"Verify: hermes -p {args.profile} prompt-size")

if __name__ == "__main__":
    main()
