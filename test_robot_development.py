import json
import sqlite3
import unittest
import os
import tempfile
import time
from pathlib import Path
from unittest.mock import patch
from hermes_plugin.robot_development import tools, register

class DevelopmentTests(unittest.TestCase):
    def setUp(self):
        self.db = sqlite3.connect(":memory:")
        self.db.execute("CREATE TABLE records (id TEXT PRIMARY KEY, kind TEXT, ts REAL, body TEXT)")
        # Keep connection alive across handler calls.
        class Proxy:
            def __init__(self, db): self.db = db
            def __getattr__(self, k): return getattr(self.db,k)
            def __enter__(self): return self.db.__enter__()
            def __exit__(self,*a): return self.db.__exit__(*a)
            def close(self): pass
        self.patcher = patch.object(tools,"_connect",return_value=Proxy(self.db))
        self.patcher.start()
        self.addCleanup(self.db.close)
        self.addCleanup(self.patcher.stop)
    def call(self,name,**args):
        return json.loads(getattr(tools,name)(args))
    def test_registration(self):
        class Context:
            def __init__(self): self.names=[]
            def register_tool(self,**kw): self.names.append(kw["name"])
        c=Context()
        register(c)
        self.assertEqual(len(set(c.names)),31)
    def test_code_inert_and_review_pending(self):
        r=self.call("robot_develop_tool",title="candidate",source="raise RuntimeError('never executed')",test_plan="offline")
        self.assertFalse(r["execution_authorized"])
        a=self.call("robot_request_approval",record_id=r["record_id"],reason="review")
        self.assertEqual(a["status"],"pending_human_review")
        self.assertFalse(a["execution_authorized"])
    def test_invalid_numbers(self):
        for n in (-1,float("nan"),True):
            self.assertIn("error",self.call("robot_manage_budget",title="test",kind="income",amount_usd=n,evidence="example"))
    def test_skill_metrics(self):
        r=self.call("robot_create_skill",title="draft",steps=["observe"],safety_plan="no movement")
        a=self.call("robot_evaluate_skill",record_id=r["record_id"],trials=10,successes=8,evidence="external report")
        self.assertEqual(a["success_rate"],0.8)
        self.assertIn("error",self.call("robot_evaluate_skill",record_id=r["record_id"],trials=2,successes=3,evidence="invalid"))
    def test_cost(self):
        r=self.call("robot_evaluate_task_cost",energy_wh=1000,electricity_usd_kwh=.2,minutes=30,time_usd_hour=10,wear_usd=1)
        self.assertEqual(r["total_usd"],6.2)
    def test_unknown_parent(self):
        self.assertIn("error",self.call("robot_request_approval",record_id="unknown",reason="test"))
    def test_ledger(self):
        self.call("robot_manage_budget",title="example",kind="income",amount_usd=50,evidence="unverified")
        r=self.call("robot_manage_budget",title="example",kind="expense",amount_usd=20,evidence="unverified")
        self.assertEqual(r["unverified_ledger_usd"]["net"],30)
    def test_no_extra_approval_parameter(self):
        self.assertIn("error",self.call("robot_request_approval",record_id="unknown",reason="test",approved=True))

    def failure(self, **extra):
        return self.call("robot_learn_from_failure",title="Screwdriver grasp failed",
                         evidence="Gripper missed screwdriver",hypothesis="Orientation error",
                         next_step="Test orientation offline",**extra)
    def test_context_and_link(self):
        with tempfile.TemporaryDirectory() as d, patch.dict(os.environ,{"ROVER_PROJECT_DIR":d}):
            now=time.time()
            Path(d,"battery_state.json").write_text(json.dumps({"last_reading_ts":now,"soc_percent":80}))
            Path(d,"fault_log.jsonl").write_text(json.dumps({"ts":now,"category":"arm_fault","detail":"Example"})+"\n"+json.dumps({"ts":now-10000,"category":"old"})+"\n")
            c=self.call("robot_capture_failure_context",title="Failure snapshot")
            self.assertEqual(len(c["snapshot"]["logs"]["fault_log.jsonl"]["events"]),1)
            self.assertFalse(c["snapshot"]["host_snapshot"]["battery"]["stale"])
            f=self.failure(capture_id=c["record_id"])
            self.assertIn("record_id",f)
            self.assertIn("error",self.failure(capture_id="missing"))
    def test_retrieval_and_ranking(self):
        f=self.failure(category="grasp",severity=4)
        self.failure(category="grasp",severity=3)
        self.failure(category="power",severity=2)
        a=self.call("robot_analyze_failure_patterns",days=7)
        self.assertEqual(a["categories"][0]["category"],"grasp")
        self.assertEqual(a["categories"][0]["priority_score"],7)
        self.assertEqual(len(self.call("robot_find_similar_failures",query="screwdriver")["matches"]),3)
        self.call("robot_record_success",title="Screwdriver placed",task="screwdriver",outcome="placed",evidence="operator report")
        r=self.call("robot_retrieve_experience",query="screwdriver",limit=10)
        self.assertEqual(len(r["matches"]),4)
        self.assertFalse(r["execution_authorized"])
        self.assertEqual(self.call("robot_get_experience_record",record_id=f["record_id"])["body"]["severity"],4)
    def test_experiment_and_lesson_chain(self):
        f=self.failure()
        h=self.call("robot_generate_hypothesis",record_id=f["record_id"],hypothesis="Orientation",evidence="Observed",alternative="Depth")
        e=self.call("robot_create_experiment",record_id=h["record_id"],title="Offline comparison",baseline="Center",candidate="Orientation",metric="Success",controls="Same recorded scenes",stop_conditions="No hardware access")
        data=dict(record_id=e["record_id"],baseline_trials=10,baseline_successes=5,candidate_trials=10,candidate_successes=8,evidence="External offline results")
        c=self.call("robot_compare_experiment_results",**data)
        self.assertEqual(c["delta_percentage_points"],30)
        self.assertFalse(c["execution_authorized"])
        self.assertIn("error",self.call("robot_compare_experiment_results",**dict(data,candidate_successes=11)))
        l=self.call("robot_record_lesson",record_id=c["record_id"],title="Orientation hypothesis",lesson="Compare orientation",evidence="Reported trials")
        self.assertEqual(l["status"],"pending_independent_review")
        self.assertIn("error",self.call("robot_record_lesson",record_id=f["record_id"],title="Bad link",lesson="Example",evidence="Example"))
    def test_invalid_metadata(self):
        self.assertIn("error",self.failure(severity=6))
        self.assertIn("error",self.failure(category="unknown"))
        self.assertIn("error",self.call("robot_find_similar_failures",query="the and"))
        self.assertIn("error",self.call("robot_get_experience_record",record_id="missing"))

    def test_task_lifecycle(self):
        self.failure(category="grasp",severity=3)
        start=self.call("robot_before_task",task="Screwdriver grasp",expected="Secure object",category="grasp")
        ident=start["task_run_id"]
        self.assertTrue(start["experience"]["matches"])
        self.assertFalse(start["execution_authorized"])
        self.assertEqual(self.call("robot_list_open_tasks")["open_tasks"][0]["task_run_id"],ident)
        with patch.object(tools,"_inspect",return_value={"battery":None}):
            finish=self.call("robot_after_task",task_run_id=ident,outcome="failure",evidence="Missed object")
        self.assertEqual(finish["status"],"recorded_closed")
        again=self.call("robot_after_task",task_run_id=ident,outcome="success",evidence="duplicate")
        self.assertEqual(again["result_id"],finish["result_id"])
        self.assertEqual(again["status"],"already_closed")
        self.assertEqual(self.call("robot_list_open_tasks")["open_tasks"],[])
        record=self.call("robot_get_experience_record",record_id=finish["result_id"])
        self.assertEqual(record["body"]["outcome"],"failure")
        self.assertIn("snapshot",record["body"])
    def test_idle_eligibility(self):
        with patch.object(tools.task_hooks,"_read_mission",return_value="completed"), patch.object(tools,"_inspect",return_value={"battery":{"soc_percent":80,"stale":False}}), patch.dict(os.environ,{"ROVER_PROJECT_DIR":""}):
            start=self.call("robot_before_task",task="Organize tools",expected="Organized")
            self.assertEqual(self.call("robot_on_idle")["reason"],"open_task_run")
            self.call("robot_after_task",task_run_id=start["task_run_id"],outcome="success",evidence="reported")
            self.assertEqual(self.call("robot_on_idle")["reason"],"recent_observed_activity")
            with self.db:
                self.db.execute("UPDATE records SET ts=ts-1000")
            idle=self.call("robot_on_idle")
            self.assertEqual(idle["status"],"planning_opportunities_recorded")
            self.assertFalse(idle["execution_authorized"])
            self.assertFalse(idle["physical_idle_verified"])
            self.assertEqual(self.call("robot_on_idle")["reason"],"cooldown")
    def test_idle_unknown_or_low_battery(self):
        with patch.object(tools.task_hooks,"_read_mission",return_value="unknown"):
            self.assertEqual(self.call("robot_on_idle")["reason"],"mission_busy_pending_or_unknown")
        with patch.object(tools.task_hooks,"_read_mission",return_value="completed"),patch.object(tools,"_inspect",return_value={"battery":{"soc_percent":20,"stale":False}}):
            self.assertEqual(self.call("robot_on_idle")["reason"],"battery_unknown_stale_or_at_reserve")
    def test_unknown_task_run(self):
        self.assertIn("error",self.call("robot_after_task",task_run_id="missing",outcome="success",evidence="none"))

if __name__ == "__main__":
    unittest.main()
