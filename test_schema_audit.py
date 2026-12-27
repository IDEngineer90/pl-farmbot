"""Offline checks for schema audit and critical compact-tool contracts."""
import unittest
from pathlib import Path
from schema_audit import compare_contracts, load_schema, schema_bytes
from copy import deepcopy

ROOT = Path(__file__).resolve().parent


class SchemaAuditTests(unittest.TestCase):
    def test_description_changes_allowed(self):
        original = {"tool": {"name": "tool", "description": "Verbose", "parameters": {
            "type": "object", "properties": {"x": {"type": "number", "description": "Distance in metres"}},
            "required": ["x"], "additionalProperties": False}}}
        compact = deepcopy(original)
        compact["tool"]["description"] = "Short"
        compact["tool"]["parameters"]["properties"]["x"]["description"] = "Metres"
        self.assertTrue(compare_contracts(original, compact))
        self.assertLess(schema_bytes(compact), schema_bytes(original))
        compact["tool"]["parameters"]["properties"]["x"]["maximum"] = 2
        self.assertFalse(compare_contracts(original, compact))

    def test_critical_movement_contracts(self):
        rover = load_schema(ROOT, "rover_control")
        pulse = rover["platform_drive"]
        timed = rover["platform_drive_timed"]
        self.assertEqual(pulse["parameters"]["properties"]["duration_s"]["maximum"], 5)
        self.assertEqual(timed["parameters"]["properties"]["duration_s"]["maximum"], 18)
        self.assertEqual(pulse["parameters"]["properties"]["direction"]["enum"], ["forward", "back", "left", "right"])
        self.assertIn("MANUAL-only", pulse["description"])
        self.assertIn("never adds duration", pulse["description"])
        self.assertIn("never auto-resumes", timed["description"])
        for name in ("arm_initialize", "arm_home", "arm_home_ordered", "arm_home_joints"):
            schema = rover[name]
            self.assertIs(schema["parameters"]["properties"]["operator_confirmed"]["default"], False)
            self.assertIn("human", schema["description"].lower())
        self.assertIn("non-digger", rover["arm_home_joints"]["description"])
        self.assertIn("NOT physical standstill", rover["robot_stop"]["description"])

    def test_firmware_and_power_preserve_warnings(self):
        firmware = load_schema(ROOT, "robot_firmware")
        self.assertIn("maintenance stays engaged", firmware["firmware_upload"]["description"])
        self.assertIn("not build identity", firmware["firmware_verify"]["description"])
        power = load_schema(ROOT, "robot_power")
        self.assertIn("never live", power["robot_get_battery_status"]["description"])
        self.assertIn("reserve_reached=true", power["robot_estimate_runtime"]["description"])


if __name__ == "__main__":
    unittest.main()
