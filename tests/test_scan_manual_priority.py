"""Execute actual scan admission and dispatch recheck helpers without hardware."""
import ast
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
import install_rtk_agent_assist as installer

REF=Path(__file__).resolve().parents[1]/"hermes_plugin"/"rover_control"


class ScanPriority(unittest.TestCase):
    def setUp(self):
        self.status=dict(scan_hold="scan-id",camera_serial="camera",mode="MANUAL",
                         last_cmd="S",maintenance_mode=False,drive_pending=False,
                         local_manual_override=False)
        self.ns=dict(mapping_off=lambda:None,core=SimpleNamespace(
            _bridge_call_require_ack=lambda command:self.status.copy()))
        source=(REF/"scan_tools.py").read_text()
        exec(installer.function(source,"base"),self.ns)
        survey=next(n for n in ast.parse(source).body if isinstance(n,ast.ClassDef) and n.name=="Survey")
        method=next(n for n in survey.body if isinstance(n,ast.FunctionDef) and n.name=="before_dispatch")
        exec(compile(ast.Module(body=[method],type_ignores=[]),"<scan dispatch guard>","exec"),self.ns)
        self.worker=SimpleNamespace(meta={"config":{"camera_serial":"camera"}},key="scan-id")

    def test_idle_scan_allowed_before_takeover(self):
        self.ns["base"]("camera","scan-id")
        self.ns["before_dispatch"](self.worker)

    def test_manual_takeover_blocks_next_scan_dispatch_even_after_jog_ends(self):
        self.status["local_manual_override"]=True
        with self.assertRaisesRegex(ValueError,"local operator"):
            self.ns["base"]("camera","scan-id")
        with self.assertRaisesRegex(ValueError,"local operator"):
            self.ns["before_dispatch"](self.worker)
        self.assertEqual(self.status["scan_hold"],"scan-id")

    def test_administrative_park_release_can_check_while_local_control_is_stopped(self):
        self.status["local_manual_override"]=True
        self.ns["base"]("camera","scan-id",allow_local_park_release=True)
        self.status["drive_pending"]=True
        with self.assertRaises(ValueError):
            self.ns["base"]("camera","scan-id",allow_local_park_release=True)

    def test_old_bridge_missing_ownership_is_not_allowed_to_dispatch_arm_scan(self):
        del self.status["local_manual_override"]
        with self.assertRaises(ValueError):
            self.ns["before_dispatch"](self.worker)

    def test_installer_patches_existing_scanner_and_is_idempotent(self):
        # Build the prior known functions from current sources by removing
        # only the new ownership checks; unrelated local comments survive.
        scan=(REF/"scan_tools.py").read_text().replace(
            ", *, allow_local_park_release=False","",1).replace(
            '    if status.get("local_manual_override") is not False and not allow_local_park_release:\n'
            '        raise ValueError("local operator has control; scan interrupted; do not continue")\n',"",1).replace(
            '        if result["success"]:\n            base(scan.meta["config"]["camera_serial"], scan.key)\n',"",1).replace(
            ", allow_local_park_release=True","")
        begin=scan.index("    def before_dispatch(self):")
        scan=scan[:begin]+scan[scan.index("    def after_step(self, index):",begin):]
        advanced=(REF/"advanced_tools.py").read_text().replace("            if scan:\n                scan.before_dispatch()\n","",1)
        with tempfile.TemporaryDirectory() as tmp:
            local=Path(tmp)
            (local/"scan_tools.py").write_text("# local note\n"+scan)
            (local/"advanced_tools.py").write_text(advanced)
            changes=installer.scan_priority_changes(local,REF)
            self.assertEqual(set(changes),{local/"scan_tools.py",local/"advanced_tools.py"})
            for path,data in changes.items():path.write_text(data)
            self.assertTrue((local/"scan_tools.py").read_text().startswith("# local note\n"))
            self.assertEqual(installer.scan_priority_changes(local,REF),{})


if __name__=="__main__":
    unittest.main()
