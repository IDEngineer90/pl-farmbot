"""Measure robot plugin schema sizes and compare descriptions without loading handlers.

Run from the repository: python3 schema_audit.py
Compare a trusted pre-change checkout: python3 schema_audit.py --baseline /path/to/checkout
Counts compact UTF-8 JSON bytes, not LLM tokens or the complete Hermes prompt.
The included schema modules are imported without their plugin __init__ modules.
No controller, model, network, hardware, or tool execution is involved.
"""

import argparse
import importlib.util
import json
from pathlib import Path
import sys
import types
import uuid

MODULES = ("rover_control", "robot_firmware", "robot_power", "robot_development")


def load_schema(root, plugin):
    """Load the schema-only module in an isolated temporary package."""
    folder = Path(root).resolve() / "hermes_plugin" / plugin
    prefix = "_schema_audit_" + uuid.uuid4().hex
    package = types.ModuleType(prefix)
    package.__path__ = [str(folder)]
    sys.modules[prefix] = package
    try:
        spec = importlib.util.spec_from_file_location(prefix + ".schemas", folder / "schemas.py")
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        spec.loader.exec_module(module)
        return module.TOOL_SCHEMAS
    finally:
        for name in tuple(sys.modules):
            if name == prefix or name.startswith(prefix + "."):
                del sys.modules[name]


def structural_contract(value):
    """Mask only schema annotation text; preserve keys, types and other values."""
    if isinstance(value, dict):
        return {
            key: "" if key == "description" and isinstance(item, str) else structural_contract(item)
            for key, item in value.items()
        }
    if isinstance(value, list):
        return [structural_contract(item) for item in value]
    return value


def schema_bytes(tools):
    """Serialize the schema list in compact form, preserving field order."""
    return len(json.dumps(list(tools.values()), ensure_ascii=False, separators=(",", ":")).encode("utf-8"))


def compare_contracts(before, after):
    """Check that only description values changed and schema order is stable."""
    return list(before) == list(after) and json.dumps(
        structural_contract(before), sort_keys=True
    ) == json.dumps(structural_contract(after), sort_keys=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument("--baseline", type=Path, help="Trusted comparison checkout")
    args = parser.parse_args()
    rows, result_ok = [], True
    for plugin in MODULES:
        current = load_schema(args.root, plugin)
        row = dict(plugin=plugin, tools=len(current), current_bytes=schema_bytes(current))
        if args.baseline:
            previous = load_schema(args.baseline, plugin)
            row["baseline_bytes"] = schema_bytes(previous)
            row["saved_bytes"] = row["baseline_bytes"] - row["current_bytes"]
            row["reduction_percent"] = round(100 * row["saved_bytes"] / row["baseline_bytes"], 2)
            row["description_only"] = compare_contracts(previous, current)
            row["changed_tools"] = sum(previous.get(name) != schema for name, schema in current.items())
            result_ok &= row["description_only"]
        rows.append(row)
    print(json.dumps(rows, indent=2))
    return 0 if result_ok else 1


if __name__ == "__main__":
    sys.exit(main())
