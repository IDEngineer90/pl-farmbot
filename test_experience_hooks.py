import importlib.util
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

# Import the pure observer without importing hardware-dependent rover_control.
path=Path(__file__).resolve().parent/"hermes_plugin/rover_control/experience_hooks.py"
spec=importlib.util.spec_from_file_location("experience_hooks",path)
h=importlib.util.module_from_spec(spec)
spec.loader.exec_module(h)

class HooksTests(unittest.TestCase):
    def test_ack_not_success(self):
        r=h.observation("platform_drive",{"direction":"forward"},'{"msg":"ack"}',.01)
        self.assertEqual(r[1],h.OBSERVED)
        self.assertIn("not_verified",r[3]["outcome"])
    def test_errors_and_flags(self):
        for raw in ('{"msg":"error","data":"bad direction"}','{"success":false}','{"msg":"robot_pos","flag":"EB"}','{"flag":"EC100000"}'):
            self.assertEqual(h.observation("arm_move_joints",{},raw,0)[1],h.FAILURE)
    def test_mission(self):
        for status,kind in (("done",h.SUCCESS),("failed",h.FAILURE),("skipped",h.OBSERVED)):
            raw=json.dumps({"msg":"mission_progress","completed_task":{"id":"plant seedling","status":status}})
            self.assertEqual(h.observation("mission_complete_task",{},raw,0)[1],kind)
    def test_gripper_not_verified(self):
        self.assertEqual(h.observation("arm_gripper_close",{},'{"result":true}',0)[1],h.OBSERVED)
    def test_preserves_result_and_stop(self):
        records=[]
        o=h.Observer(writer=lambda r: records.append(r) or True)
        def handler(args,**kw): return '{"msg":"ack"}'
        self.assertIs(o.wrap("robot_stop",handler),handler)
        self.assertIs(o.wrap("arm_stop",handler),handler)
        self.assertEqual(o.wrap("platform_drive",handler)({}),handler({}))
        o.queue.join()
        self.assertEqual(len(records),1)
    def test_writer_failure_does_not_change_reply(self):
        def fail(record): raise OSError("disk")
        o=h.Observer(writer=fail)
        self.assertEqual(o.wrap("platform_drive",lambda args:'{"msg":"ack"}')({}),'{"msg":"ack"}')
        o.queue.join()
        self.assertEqual(o.dropped,1)
    def test_readback_and_cap(self):
        with tempfile.TemporaryDirectory() as d, patch.object(h,"database_path",return_value=Path(d)/"records.sqlite3"),patch.object(h,"MAX_AUTO",1):
            record=h.observation("mission_complete_task",{},'{"msg":"mission_progress","completed_task":{"id":"plant seedling","status":"failed"}}',0)
            self.assertTrue(h._write(record))
            self.assertFalse(h._write(record))
            raw='{"msg":"mission_progress","current_task":{"id":"plant seedling"}}'
            result=json.loads(h.planning_memory(raw))
            self.assertTrue(result["experience_advisory"]["advisory_only"])
            self.assertEqual(result["experience_advisory"]["matches"][0]["record_id"],record[0])
    def test_exceptions_preserved(self):
        o=h.Observer(writer=lambda r:True)
        def fail(args): raise RuntimeError("original")
        with self.assertRaisesRegex(RuntimeError,"original"):
            o.wrap("platform_drive",fail)({})
        o.queue.join()

if __name__=="__main__":
    unittest.main()
