"""Task tooling exercises only synthetic maps, measured fixtures, fake serial."""
import hashlib
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np
from test_arm_relative import RelativeFake, tools, ARM_STATE
from rover_control import register
from rover_control import advanced_tools as adv
from rover_control import semantic_tools as semantic
from rover_control import operator_store as ops
import robot_navigation as nav
import robot_trajectory as traj


def grid():
    return {"verified":True,"map_id":"test-map","timestamp":time.time(),
            "resolution_m":.1,"origin_m":[0,0],"cells":[[0]*25 for _ in range(25)]}


def pose():
    return {"verified":True,"map_id":"test-map","timestamp":time.time(),
            "x_m":.75,"y_m":.75,"yaw_deg":0,"position_error_m":.01}


CFG={"verified":True,"footprint_radius_m":.15,"max_pose_error_m":.05}


def fixture():
    defaults=json.dumps({key:90 for i in range(1,7) for key in (f"J{i}NegLim",f"J{i}PosLim")}).encode()
    digest=hashlib.sha256(defaults).hexdigest()
    geometry={"verified":True,"config_sha256":digest,"dh":[[100,0,0,0,1] for _ in range(6)],
              "capsules":[{"link":i,"a_mm":[0,0,0],"b_mm":[1,0,0],"radius_mm":2} for i in range(7)],
              "allowed_contact_pairs":[],"margin_mm":1}
    scene={"coverage_verified":True,"frame":"ar4_base","timestamp":100,"config_sha256":digest,
           "ext_axes":[0,0,0],"workspace_mm":[[-50,-50,-50],[700,100,50]],"obstacles_mm":[]}
    plan={"kind":"saved_position","start":{"joints":[0]*6,"ext_axes":[0,0,0],"config_sha256":digest},
          "target_joints":[1,0,0,0,0,0],"target_ext_axes":[0,0,0]}
    return plan,geometry,scene,defaults


class GeometryTests(unittest.TestCase):
    def test_clear_synthetic_joint_box(self):
        self.assertTrue(traj.validate(*fixture(),now=100)["path_validated"])
    def test_obstacle(self):
        p,g,s,d=fixture();s["obstacles_mm"]=[[[98,-5,-5],[102,5,5]]]
        self.assertFalse(traj.validate(p,g,s,d,now=100)["path_validated"])
    def test_self_collision(self):
        p,g,s,d=fixture();g["dh"][0][0]=0
        r=traj.validate(p,g,s,d,now=100)
        self.assertTrue(any(v["reason"]=="POSSIBLE_SELF_COLLISION" for v in r["violations"]))
    def test_missing_geometry_stale_scene(self):
        for field in ("geometry","scene"):
            p,g,s,d=fixture()
            if field=="geometry":g["verified"]=False
            else:s["timestamp"]=90
            with self.assertRaises(ValueError):traj.validate(p,g,s,d,now=100)
    def test_cartesian_not_approved(self):
        p,g,s,d=fixture();p["kind"]="relative_xyz"
        self.assertFalse(traj.validate(p,g,s,d,now=100)["path_validated"])
    def test_scene_timestamp_refresh_hash_stable(self):
        p,g,s,d=fixture();a=traj.validate(p,g,s,d,now=100);s["timestamp"]=101
        b=traj.validate(p,g,s,d,now=101)
        self.assertEqual(a["scene_sha256"],b["scene_sha256"])


class NavigationTests(unittest.TestCase):
    def test_route_and_unknown_wall(self):
        data=grid();q=pose()
        self.assertTrue(nav.route(data,q,CFG,[1.75,1.75])["collision_checked_on_snapshot"])
        for row in data["cells"]:row[12]=-1
        with self.assertRaises(ValueError):nav.route(data,q,CFG,[1.75,1.75])
    def test_stale_and_unverified(self):
        data=grid();q=pose();q["timestamp"]-=10
        with self.assertRaises(ValueError):nav.route(data,q,CFG,[1.75,1.75])
        q=pose()
        with self.assertRaises(ValueError):nav.route(data,q,{"verified":False},[1.75,1.75])
    def test_change_unknown_not_cleared(self):
        a=grid();b=grid();a["cells"][0][0]=1;b["cells"][0][0]=-1
        b["cells"][1][1]=1;a["cells"][2][2]=1
        r=nav.compare(a,b)
        self.assertEqual((r["newly_occupied_count"],r["newly_free_count"],r["unknown_transition_count"]),(1,1,1))


class TaskTests(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory();self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name);self.fake=RelativeFake()
        for p in (patch.object(ops,"ROOT",self.root),patch.object(adv,"PROJECT",self.root),
                  patch.object(tools,"_arm",self.fake),patch.object(tools,"_ARM_MAINTENANCE",False),
                  patch.object(tools,"_arm_stop_generation",0),patch.dict("os.environ",{"ROVER_REQUIRE_CONTROL_LEASE":"0"})):
            p.start();self.addCleanup(p.stop)
        ARM_STATE.note_disconnected(); ARM_STATE.note_connected()
        ARM_STATE.mark_calibrated(range(1,10)); ARM_STATE.advance("READY")
        self.addCleanup(ARM_STATE.note_disconnected)

    def call(self,tool,**args):
        return json.loads(getattr(adv,tool)(args))

    def navigation(self):
        ops.write(self.root/"local_map.json",grid())
        ops.write(self.root/"localization.json",pose())
        ops.write(self.root/"navigation_config.json",CFG)

    def test_registration(self):
        found={}
        class Context:
            def register_tool(self,**kw):found[kw["name"]]=kw
        register(Context())
        new=[k for k,v in found.items() if v["handler"].__module__==adv.__name__]
        self.assertEqual(len(new),27)
        self.assertIn("arm_execute_sequence",new)
        self.assertIn("robot_compare_models",new)

    def test_semantic_tool_registration(self):
        found={}
        class Context:
            def register_tool(self,**kw):found[kw["name"]]=kw
        register(Context())
        self.assertEqual({k for k,v in found.items() if v["handler"].__module__==semantic.__name__},
            {"robot_memory_store","robot_memory_search","robot_memory_recognize_place",
             "robot_memory_sync","robot_memory_stats"})

    def test_semantic_mirror_queues_without_network_or_localizer(self):
        with patch.dict("os.environ",{"ROBOT_MEMORY_URL":"http://127.0.0.1:1"}):
            result=self.call("robot_remember_location",name="tool shelf")
            self.assertIsNone(result["xy_m"])
            self.assertEqual(result["semantic_memory"]["status"],"queued")
            result=self.call("robot_remember_object",object="wrench",location="tool shelf")
            self.assertEqual(result["semantic_memory"]["status"],"queued")
            self.assertEqual(semantic.memory.Outbox(self.root).stats()["pending"],2)
            with patch.object(semantic, "find_candidates", return_value={"candidates":[{"name":"spanner"}]}):
                hit=self.call("robot_find_object",object="spanner")
                self.assertIsNone(hit["last_known"])
                self.assertFalse(hit["verified_current"])
                self.assertEqual(hit["semantic_candidates"]["candidates"][0]["name"],"spanner")
            self.assertIn("error",self.call("platform_navigate_to_location",name="tool shelf"))

    def test_semantic_tool_rejects_arbitrary_paths(self):
        with patch.dict("os.environ",{"ROBOT_MEMORY_URL":"http://127.0.0.1:1"}):
            result=json.loads(semantic.robot_memory_store({"kind":"object","name":"wrench",
                    "image_path":"/etc/passwd"}))
            self.assertIn("error",result)
            self.assertEqual(semantic.memory.Outbox(self.root).stats()["pending"],0)

    def test_symbolic_memory_without_localizer(self):
        r=self.call("robot_remember_location",name="tool shelf")
        self.assertIsNone(r["xy_m"])
        self.call("robot_remember_object",object="wrench",location="tool shelf")
        r=self.call("robot_find_object",object="Wrench")
        self.assertEqual(r["last_known"]["location"],"tool shelf")
        self.assertFalse(r["verified_current"])
        self.assertIn("error",self.call("platform_navigate_to_location",name="tool shelf"))

    def test_mapped_location(self):
        self.navigation()
        self.assertEqual(self.call("robot_remember_location",name="workbench")["xy_m"],[.75,.75])
        r=self.call("platform_navigate_to_location",name="workbench")
        self.assertFalse(r["execution_allowed"])
        self.assertEqual(r["target_xy_m"],[.75,.75])

    def test_map_snapshot_comparison(self):
        self.navigation();self.call("robot_get_local_map",save_as="a")
        data=grid();data["cells"][4][4]=1;ops.write(self.root/"local_map.json",data)
        r=self.call("robot_compare_environment",before="a")
        self.assertEqual(r["newly_occupied_count"],1)

    def test_calibration_record_no_movement(self):
        for value in (.5,.51,.49):
            r=self.call("platform_calibrate_motion",direction="forward",duration_s=2,measured=value,operator_confirmed=True)
        self.assertTrue(r["consistent_estimate"])
        self.assertFalse(r["verified_calibration"])
        r=self.call("platform_move_distance",meters=1)
        self.assertAlmostEqual(r["estimated_duration_s"],4)
        self.assertFalse(r["execution_allowed"])
        self.assertIn("localization_blocker",r)

    def test_rotation_uncommissioned(self):
        self.assertFalse(self.call("platform_rotate_degrees",degrees=90)["execution_allowed"])
        self.assertFalse(self.call("platform_rotate_degrees",degrees=-90)["calibration_available"])

    def test_navigation_preview_only(self):
        self.navigation()
        self.assertFalse(self.call("platform_move_distance",meters=.5)["execution_allowed"])
        self.assertFalse(self.call("platform_explore_area")["execution_allowed"])

    def test_grasp_preview_requires_confirmation(self):
        self.assertIn("error",self.call("arm_pick_object",object="wrench"))
        obs={"center_base_mm":[1,2,3],"principal_axis_base":[1,0,0],"axis_ratio":3}
        cand={"grasp_flange_pose_mm_deg":[1,2,3,0,0,0],"pregrasp_flange_pose_mm_deg":[1,2,83,0,0,0]}
        with patch.object(tools,"arm_get_object_relative_pose",return_value=json.dumps(obs)),patch.object(tools,"arm_generate_grasp_candidates",return_value=json.dumps({"candidates":[cand]})):
            r=self.call("arm_pick_object",object="wrench",stationary_confirmed=True)
            self.assertFalse(r["execution_allowed"])
            self.assertEqual(r["steps"][0][0]["action"],"move_to_pregrasp")
        self.assertEqual(self.fake.sent_moves,[])

    def test_grasp_vision_advisory(self):
        with patch.object(tools,"platform_describe_image",return_value=json.dumps({"description":'{"observation":"held","reason":"visible"}'})):
            r=self.call("arm_verify_grasp",object="wrench",stationary_confirmed=True)
        self.assertEqual(r["observation"],"held")
        self.assertFalse(r["grasp_verified"])

    def test_unapproved_sequence(self):
        plan=self.call("arm_execute_sequence",waypoints=[[2,2,3,4,45,.25]])["plan"]
        self.assertIn("error",self.call("arm_execute_sequence",execute=True,plan_id=plan["plan_id"],operator_confirmed=True))
        self.assertEqual(self.fake.sent_moves,[])

    def test_approved_sequence_uses_exact_waypoints(self):
        waypoints=[[2,2,3,4,45,.25],[3,2,3,4,45,.25]]
        assessment={"path_validated":True,"scene_sha256":"s","geometry_sha256":"g"}
        with patch.object(traj,"check_local",return_value=assessment):
            plan=self.call("arm_execute_sequence",waypoints=waypoints)["plan"]
            ops.write(ops.plan_path(plan["plan_id"],"approvals"),{"plan_sha256":plan["plan_sha256"],"path_validated":True,"validator":traj.VALIDATOR,"scene_sha256":"s","geometry_sha256":"g"})
            r=self.call("arm_execute_sequence",execute=True,plan_id=plan["plan_id"],operator_confirmed=True)
            self.assertTrue(r["success"],r)
            self.assertEqual(r["completed_waypoints"],2)
            self.assertEqual([m[0] for m in self.fake.sent_moves],waypoints)
            self.assertIn("error",self.call("arm_execute_sequence",execute=True,plan_id=plan["plan_id"],operator_confirmed=True))
        self.assertEqual(len(self.fake.sent_moves),2)

    def test_skill_simulation_and_fault_injection(self):
        r=self.call("robot_execute_skill",skill="plant_seedling",parameters={"object":"seedling"})
        self.assertEqual(r["status"],"simulated")
        self.assertTrue(self.call("robot_test_skill",skill="plant_seedling",parameters={"object":"seedling"})["passed"])
        self.assertEqual(self.call("robot_execute_skill",skill="plant_seedling",parameters={"object":"seedling"},dry_run=False)["status"],"preview_only")
        self.assertEqual(self.fake.sent_moves,[])

    def test_async_readonly_cancel(self):
        entered=threading.Event();release=threading.Event()
        def wait(args):
            entered.set();release.wait(2);return json.dumps({"arm":{"state":"READY"}})
        with patch.object(tools,"robot_get_state",side_effect=wait):
            r=self.call("robot_execute_skill",skill="inspect_robot",dry_run=False)
            runid=r["run_id"]
            self.assertTrue(entered.wait(2))
            self.assertTrue(self.call("robot_cancel_skill",run_id=runid)["cancel_requested"])
            release.set()
            for _ in range(100):
                status=self.call("robot_get_skill_progress",run_id=runid)
                if status["status"]=="cancelled":break
                time.sleep(.01)
            self.assertEqual(status["status"],"cancelled")
            self.assertEqual(len(status["completed_steps"]),1)

    def test_learning_and_performance_no_fake_physical_data(self):
        with patch("fault_log.read_recent_faults",return_value=[{"category":"arm_comms","detail":"disconnect"}]):
            r=self.call("robot_learn_from_failure")
        self.assertEqual(r["counts"],{"communications":1})
        self.assertFalse(r["automatic_changes"])
        self.assertIsNone(self.call("robot_evaluate_performance")["physical_task_success_rate"])

    def test_model_benchmark_no_execution(self):
        def ask(model,prompt):
            _,tool,params=next(c for c in adv.BENCHMARK if c[0]==prompt)
            return {"message":{"tool_calls":[{"function":{"name":tool,"arguments":params}}]}}
        with patch.object(adv,"_ask_model",side_effect=ask):
            r=self.call("robot_compare_models",models=["gemma4:e4b"])
        self.assertEqual(r["results"][0]["passed"],5)
        self.assertEqual(r["hardware_calls"],0)
        self.assertEqual(self.fake.sent_moves,[])

if __name__=="__main__":
    unittest.main()
