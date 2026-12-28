"""Offline tests: no real plugin handlers, Hermes, model or hardware required."""
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import os

from agent_tool_filter import FilteredRegistration
from agent_tool_roles import ROLES, PLUGIN_NAMES
from install_agent_tools import ROOT, validate_roles, manifest_tools, build_packages, apply_role
from schema_audit import load_schema, schema_bytes


class FakeContext:
    def __init__(self):
        self.registered = {}
    def register_tool(self, *, name, **kwargs):
        self.registered[name] = kwargs


class RolesTests(unittest.TestCase):
    def test_all_declared_tools_covered_with_budgets(self):
        validate_roles()
        for role, groups in ROLES.items():
            self.assertLessEqual(sum(map(len, groups.values())), 20, role)
        for plugin in PLUGIN_NAMES:
            declared = set(manifest_tools((ROOT / "hermes_plugin" / plugin / "plugin.yaml").read_text())[3])
            assigned = {name for group in ROLES.values() for name in group.get(plugin, ())}
            self.assertEqual(declared, assigned, plugin)
        self.assertEqual(sum(map(len, ROLES["operator"].values())), 20)
        self.assertNotIn("robot_firmware", ROLES["operator"])
        self.assertIn("robot_stop", ROLES["operator"]["rover_control"])
        self.assertIn("robot_release_control", ROLES["operator"]["rover_control"])

    def test_operator_schemas_budget(self):
        total = 0
        for plugin, names in ROLES["operator"].items():
            schemas = load_schema(ROOT, plugin)
            total += schema_bytes({name: schemas[name] for name in names})
        self.assertLess(total, 10_000)

    def test_registration_preserves_schema_and_handler(self):
        ctx = FakeContext()
        proxy = FilteredRegistration(ctx, ("yes",))
        schema = {"name": "yes", "parameters": {"required": ["approval"]}}
        def handler(args, **kw):
            raise AssertionError("must not call handler during registration")
        proxy.register_tool(name="no", schema={}, handler=handler, toolset="robot")
        proxy.register_tool(name="yes", schema=schema, handler=handler, toolset="robot")
        self.assertEqual(ctx.registered, {})
        proxy.publish()
        self.assertEqual(set(ctx.registered), {"yes"})
        self.assertIs(ctx.registered["yes"]["schema"], schema)
        self.assertIs(ctx.registered["yes"]["handler"], handler)

    def test_missing_tool_cannot_publish_partial_role(self):
        ctx = FakeContext()
        proxy = FilteredRegistration(ctx, ("a", "b"))
        proxy.register_tool(name="a", schema={})
        with self.assertRaises(RuntimeError):
            proxy.publish()
        self.assertEqual(ctx.registered, {})

    def test_all_roles_generate_exact_manifest_and_valid_python(self):
        for role, selection in ROLES.items():
            with tempfile.TemporaryDirectory() as tmp:
                stage = Path(tmp)
                build_packages(stage, role)
                for plugin in PLUGIN_NAMES:
                    package = stage / plugin
                    actual = set(manifest_tools((package / "plugin.yaml").read_text())[3])
                    self.assertEqual(actual, set(selection.get(plugin, ())), (role, plugin))
                    compile((package / "__init__.py").read_text(), str(package), "exec")

    def test_wrapper_registers_only_allowed_tools_in_fake_plugin(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "source"
            root.mkdir()
            (root / "agent_tool_filter.py").write_text((ROOT / "agent_tool_filter.py").read_text())
            for plugin in PLUGIN_NAMES:
                p = root / "hermes_plugin" / plugin
                p.mkdir(parents=True)
                text = (ROOT / "hermes_plugin" / plugin / "plugin.yaml").read_text()
                (p / "plugin.yaml").write_text(text)
                names = manifest_tools(text)[3]
                (p / "__init__.py").write_text(
                    "def register(ctx):\n"
                    f"    for n in {names!r}:\n"
                    "        ctx.register_tool(name=n, schema={'name': n}, handler=lambda *a: None, toolset='test')\n"
                )
            stage = Path(tmp) / "stage"
            stage.mkdir()
            build_packages(stage, "operator", root)
            for plugin in PLUGIN_NAMES:
                name = "test_role_pkg_" + plugin
                path = stage / plugin / "__init__.py"
                spec = importlib.util.spec_from_file_location(name, path, submodule_search_locations=[str(path.parent)])
                module = importlib.util.module_from_spec(spec)
                sys.modules[name] = module
                try:
                    spec.loader.exec_module(module)
                    ctx = FakeContext()
                    module.register(ctx)
                    self.assertEqual(set(ctx.registered), set(ROLES["operator"].get(plugin, ())))
                finally:
                    for key in list(sys.modules):
                        if key == name or key.startswith(name + "."):
                            sys.modules.pop(key)

    def test_install_backups_and_does_not_touch_other_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            home = Path(tmp)
            original = home / "plugins" / "rover_control"
            original.mkdir(parents=True)
            (original / "custom.txt").write_text("old")
            (home / "SOUL.md").write_text("identity")
            other = home / "plugins" / "unrelated"
            other.mkdir()
            backup = apply_role(home, "operator")
            self.assertEqual((backup / "rover_control" / "custom.txt").read_text(), "old")
            self.assertEqual((home / "SOUL.md").read_text(), "identity")
            self.assertTrue(other.is_dir())
            self.assertEqual(len(manifest_tools((original / "plugin.yaml").read_text())[3]), 18)

    def test_failed_install_rolls_back_previous_packages(self):
        with tempfile.TemporaryDirectory() as tmp:
            home = Path(tmp)
            original = home / "plugins" / "rover_control"
            original.mkdir(parents=True)
            (original / "custom.txt").write_text("old")
            replace = os.replace
            def fail(src, dst):
                if Path(src).parent.name.startswith("robot-plugin-stage-") and Path(src).name == "robot_power":
                    raise OSError("injected failure")
                return replace(src, dst)
            with patch("install_agent_tools.os.replace", side_effect=fail):
                with self.assertRaises(OSError):
                    apply_role(home, "operator")
            self.assertEqual((original / "custom.txt").read_text(), "old")
            self.assertFalse((home / "plugins" / "robot_power").exists())

if __name__ == "__main__":
    unittest.main()
