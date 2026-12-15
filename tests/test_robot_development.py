import json
import sqlite3
import unittest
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
        self.assertEqual(len(set(c.names)),16)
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

if __name__ == "__main__":
    unittest.main()
