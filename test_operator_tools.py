"""No physical serial/HTTP movement: mocked controller and synthetic depth."""
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch
import numpy as np

from test_arm_relative import RelativeFake, tools, ARM_STATE
from rover_control import register
from rover_control import operator_store as ops
from platform_clearance import describe_clearance


class OperatorTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.fake = RelativeFake()
        self.fake.send_cartesian_targets = self.send_cartesian
        self.bridge = []
        def bridge(cmd):
            self.bridge.append(cmd)
            if cmd["cmd"] == "get_status":
                return {"msg":"status", "mode":"MANUAL"}
            if cmd["cmd"] == "check_clearance":
                return {"msg":"clearance", "state":"clear", "movement_authorized":False}
            return {"msg":"ack"}
        for p in (patch.object(tools, "_arm", self.fake),
                  patch.object(tools, "_ARM_MAINTENANCE", False),
                  patch.object(tools, "_arm_stop_generation", 0),
                  patch.object(tools, "_bridge_call", side_effect=bridge),
                  patch.object(ops, "ROOT", Path(self.tmp.name)),
                  patch.dict("os.environ", {"ROVER_REQUIRE_CONTROL_LEASE":"0"})):
            p.start()
            self.addCleanup(p.stop)
        ARM_STATE.note_disconnected()
        ARM_STATE.note_connected()
        ARM_STATE.mark_calibrated(range(1,10))
        ARM_STATE.advance("READY")
        self.addCleanup(ARM_STATE.note_disconnected)

    def send_cartesian(self, pose, ext, speed=5):
        self.fake.sent_moves.append(("cartesian", list(pose), list(ext), speed))
        self.fake.pose = list(pose)
        self.fake.pending = (list(self.fake.joints), list(ext))

    def call(self, tool_name, **args):
        return json.loads(getattr(tools,tool_name)(args))

    def approve(self, plan):
        # Simulation ONLY. In production this file must originate from an
        # independently trusted path validator, never the model itself.
        ops.write(ops.plan_path(plan["plan_id"], "approvals"),
                  {"plan_sha256":plan["plan_sha256"], "path_validated":True, "validator":"test simulator"})

    def test_register_all_nine(self):
        found = {}
        class C:
            def register_tool(self, **kw):
                found[kw["name"]] = kw
        register(C())
        for name in ("arm_move_joint_absolute","arm_move_relative_xyz","arm_save_position",
                     "arm_move_to_saved_position","arm_check_movement","platform_check_clearance",
                     "robot_get_state","robot_acquire_control","robot_release_control"):
            self.assertIn(name,found)
            self.assertIs(found[name]["handler"].__wrapped__,getattr(tools,name))
        self.assertIn("control_token",found["arm_move_joint_relative"]["schema"]["parameters"]["properties"])

    def test_absolute_one_joint(self):
        r=self.call("arm_move_joint_absolute",joint=5,degrees=0)
        self.assertTrue(r["success"],r)
        self.assertEqual(self.fake.sent_moves, [([1.,2.,3.,4.,0,.25],[12.5,3.,7.],5)])

    def test_absolute_limits(self):
        self.assertIn("error",self.call("arm_move_joint_absolute",joint=3,degrees=100))
        self.assertEqual(self.fake.sent_moves,[])

    def test_save_and_preview_persistent(self):
        r=self.call("arm_save_position",name="tray")
        self.assertTrue(r["success"],r)
        self.assertIn("error",self.call("arm_save_position",name="tray"))
        self.fake.joints[2]=7
        r=self.call("arm_move_to_saved_position",name="tray")
        self.assertFalse(r["execution_allowed"])
        self.assertEqual(r["plan"]["target_joints"][2],3)
        self.assertEqual(self.fake.sent_moves,[])
        self.assertIn("tray",self.call("robot_get_state")["saved_positions"])

    def test_saved_name_and_carriage_guard(self):
        self.assertIn("error",self.call("arm_save_position",name="../escape"))
        self.call("arm_save_position",name="park")
        self.fake.ext_axes[0]+=1
        self.assertIn("error",self.call("arm_move_to_saved_position",name="park"))
        self.assertEqual(self.fake.sent_moves,[])

    def test_cartesian_preview(self):
        r=self.call("arm_move_relative_xyz",z=30)
        self.assertFalse(r["execution_allowed"])
        self.assertFalse(r["collision_checked"])
        self.assertEqual(r["plan"]["target_pose"],[100,0,230,0,0,0])
        self.assertEqual(self.fake.sent_moves,[])

    def test_bad_cartesian_offset(self):
        for kw in ({"x":float("nan")},{"x":1000},{"x":1,"frame":"tool"},{}):
            self.assertIn("error",self.call("arm_move_relative_xyz",**kw))
        self.assertEqual(self.fake.sent_moves,[])

    def test_check_movement_read_only(self):
        r=self.call("arm_check_movement",kind="joint_absolute",joint=3,degrees=5)
        self.assertTrue(r["limits_checked"])
        self.assertFalse(r["execution_allowed"])
        self.assertEqual(self.fake.sent_moves,[])

    def test_no_approval_no_dispatch(self):
        plan=self.call("arm_move_relative_xyz",z=30)["plan"]
        r=self.call("arm_move_relative_xyz",execute=True,plan_id=plan["plan_id"],operator_confirmed=True)
        self.assertIn("PATH_APPROVAL_REQUIRED",r["error"])
        self.assertEqual(self.fake.sent_moves,[])

    def test_human_confirmation_required(self):
        plan=self.call("arm_move_relative_xyz",z=30)["plan"]
        self.approve(plan)
        self.assertIn("error",self.call("arm_move_relative_xyz",execute=True,plan_id=plan["plan_id"]))
        self.assertEqual(self.fake.sent_moves,[])

    def test_reviewed_cartesian_single_use(self):
        plan=self.call("arm_move_relative_xyz",z=30)["plan"]
        self.approve(plan)
        args=dict(execute=True,plan_id=plan["plan_id"],operator_confirmed=True)
        r=self.call("arm_move_relative_xyz",**args)
        self.assertTrue(r["success"],r)
        self.assertEqual(self.fake.sent_moves,[("cartesian",[100,0,230,0,0,0],[12.5,3.,7.],5)])
        self.assertIn("error",self.call("arm_move_relative_xyz",**args))
        self.assertEqual(len(self.fake.sent_moves),1)

    def test_saved_execute_only_after_approval(self):
        self.call("arm_save_position",name="park")
        self.fake.joints[1]=3
        plan=self.call("arm_move_to_saved_position",name="park")["plan"]
        self.approve(plan)
        self.assertTrue(self.call("arm_move_to_saved_position",execute=True,
                                 plan_id=plan["plan_id"],operator_confirmed=True)["success"])
        self.assertEqual(self.fake.joints[1],2)

    def test_changed_start_rejected(self):
        plan=self.call("arm_move_relative_xyz",z=30)["plan"]
        self.approve(plan)
        self.fake.joints[0]+=1
        r=self.call("arm_move_relative_xyz",execute=True,plan_id=plan["plan_id"],operator_confirmed=True)
        self.assertIn("changed",r["error"])
        self.assertEqual(self.fake.sent_moves,[])

    def test_changed_target_rejected(self):
        plan=self.call("arm_move_relative_xyz",z=30)["plan"]
        self.approve(plan)
        r=self.call("arm_move_relative_xyz",execute=True,plan_id=plan["plan_id"],operator_confirmed=True,z=60)
        self.assertIn("differs",r["error"])
        self.assertEqual(self.fake.sent_moves,[])

    def test_invalid_hash_and_expired_plan(self):
        plan=self.call("arm_move_relative_xyz",z=30)["plan"]
        ops.write(ops.plan_path(plan["plan_id"],"approvals"),
                  {"plan_sha256":"invalid","path_validated":True,"validator":"test"})
        args=dict(execute=True,plan_id=plan["plan_id"],operator_confirmed=True)
        self.assertIn("error", self.call("arm_move_relative_xyz",**args))
        self.approve(plan)
        with patch.object(ops.time,"time",return_value=plan["created_at"]+ops.PLAN_TTL_S+1):
            self.assertIn("expired",self.call("arm_move_relative_xyz",**args)["error"])
        self.assertEqual(self.fake.sent_moves,[])

    def test_control_lease_gates_legacy_and_new_tools(self):
        token=self.call("robot_acquire_control",owner="operator")["control_token"]
        self.assertIn("error",self.call("robot_acquire_control",owner="other"))
        self.assertIn("error",self.call("arm_move_joint_absolute",joint=5,degrees=3))
        self.assertIn("error",self.call("platform_drive",direction="forward",control_token="bad"))
        self.assertEqual(self.bridge,[])
        self.assertTrue(self.call("arm_move_joint_absolute",joint=5,degrees=3,control_token=token)["success"])
        self.assertNotIn("control_token",self.call("robot_get_state")["control"])
        r=self.call("robot_release_control",control_token=token)
        self.assertTrue(r["success"],r)
        self.assertIn({"cmd":"stop_all"},self.bridge)

    def test_stop_bypasses_control_lease(self):
        self.call("robot_acquire_control",owner="operator")
        self.assertEqual(self.call("arm_stop")["status"],"stop sent")
        self.assertEqual(self.fake.stops,1)

    def test_required_lease_mode(self):
        with patch.dict("os.environ",{"ROVER_REQUIRE_CONTROL_LEASE":"1"}):
            self.assertIn("error",self.call("arm_move_joint_absolute",joint=3,degrees=5))
        self.assertEqual(self.fake.sent_moves,[])

    def test_failed_release_retains_lease(self):
        token=self.call("robot_acquire_control",owner="operator")["control_token"]
        with patch.object(tools,"_bridge_call",return_value={"msg":"error","data":"offline"}):
            self.assertIn("error",self.call("robot_release_control",control_token=token))
        self.assertTrue(ops.public_lease()["active"])

    def test_clearance_bridge_and_unknown(self):
        r=self.call("platform_check_clearance")
        self.assertEqual(r["state"],"clear")
        self.assertFalse(r["movement_authorized"])
        with patch.object(tools,"_bridge_call",side_effect=RuntimeError("offline")):
            self.assertEqual(self.call("platform_check_clearance")["state"],"unknown")


class ClearanceTests(unittest.TestCase):
    def check(self, left, right=None, **kw):
        return describe_clearance(left,right,.001,.001,frame_ts=kw.pop("frame_ts",100),
                                  now=100,max_age_s=1,expect_right=kw.pop("expect_right",False),
                                  band_half=4,clearance_m=.6,**kw)
    def test_clear_and_obstacle(self):
        a=np.full((8,16),2000,dtype=np.uint16)
        self.assertEqual(self.check(a)["state"],"clear")
        a[4,8]=200
        self.assertEqual(self.check(a)["zones"]["center"]["state"],"blocked")
    def test_missing_stale_or_zero_unknown(self):
        a=np.full((8,16),2000,dtype=np.uint16)
        for r in (self.check(a,frame_ts=98),self.check(a,expect_right=True),self.check(np.zeros((8,16)))):
            self.assertEqual(r["state"],"unknown")
            self.assertFalse(r["movement_authorized"])
    def test_dual_camera_center_fusion(self):
        a=np.full((8,16),2000,dtype=np.uint16)
        b=a.copy()
        b[4,0]=200
        self.assertEqual(self.check(a,b,expect_right=True)["zones"]["center"]["distance_m"],.2)
    def test_sparse_zone_is_unknown(self):
        a=np.full((8,16),2000,dtype=np.uint16)
        a[:,:4]=0
        self.assertEqual(self.check(a)["zones"]["left"]["state"],"unknown")

if __name__ == "__main__":
    unittest.main()
