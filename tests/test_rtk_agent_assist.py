"""Agent notification, permission boundaries and installer tests, no real Hermes."""
import ast
import json
from pathlib import Path
import tempfile
import unittest

import yaml
import install_rtk_agent_assist as setup
from rtk_agent_watch import Events, message


class AgentTests(unittest.TestCase):
    def test_event_watcher_deduplicates_and_tracks_new_run(self):
        t=Events()
        status={"run_id":"run-a","mission_id":"mission","event_seq":2,
                "events":[{"seq":1,"kind":"run_started"},{"seq":2,"kind":"detour_plan_ready"}]}
        self.assertEqual(t.update(status),[{"seq":2,"kind":"detour_plan_ready","run_id":"run-a","mission_id":"mission"}])
        self.assertEqual(t.update(status),[])
        status.update(event_seq=3,events=[{"seq":3,"kind":"hold"}])
        rows=t.update(status)
        self.assertEqual(rows[0]["kind"],"hold")
        self.assertIn("platform_get_status",message(rows))
        self.assertIn("never restart HOLD",message(rows))
        self.assertEqual(t.update({"run_id":"run-b","event_seq":1,"events":[{"seq":1,"kind":"detour_stop_and_plan"}]})[0]["run_id"],"run-b")

    def test_side_bias_does_not_change_free_cells(self):
        import numpy as np
        from robot_navigation import astar,free
        safe=np.ones((15,15),dtype=bool)
        safe[5:10,5:10]=False
        left=astar(safe,(7,1),(7,13),"left")
        right=astar(safe,(7,1),(7,13),"right")
        self.assertTrue(any(x<5 for x,y in left))
        self.assertTrue(any(x>9 for x,y in right))
        self.assertTrue(all(free(safe,p) for p in left+right))

    def test_tool_handler_forwards_only_exact_inputs(self):
        tools=(setup.HERE/"hermes_plugin"/"rover_control"/"tools.py").read_text()
        fn=setup.function(tools,"rtk_detour_assist")
        calls=[]
        def bridge(d):
            calls.append(d)
            return {"msg":"rtk_detour_assist","accepted":True,"motion_dispatched":False}
        ns={"_bridge_call":bridge,"_ok":json.dumps,"_error":lambda s:json.dumps({"error":s})}
        exec(fn,ns)
        req={"run_id":"r","mission_id":"m","current_index":0,"event_seq":2,"preferred_side":"left"}
        accepted=json.loads(ns["rtk_detour_assist"](req))
        self.assertTrue(accepted["accepted"])
        self.assertEqual(calls,[{"cmd":"rtk_detour_assist",**req}])
        self.assertIn("error",json.loads(ns["rtk_detour_assist"]({**req,"cmd":"drive"})))
        self.assertEqual(len(calls),1)

    def test_cancel_guard_never_stops_arm(self):
        import functools
        text=(setup.HERE/"hermes_plugin"/"rover_control"/"tools.py").read_text()
        called=[]
        ns={"functools":functools,"_error":lambda s:{"error":s},
            "_task_active":lambda:True}
        exec(setup.function(text,"guarded_handler"),ns)
        guard=ns["guarded_handler"]("mission_cancel",lambda a,**kw:called.append(a) or "ok")
        self.assertIn("error",guard({}))
        self.assertIn("error",guard({"mission_id":"m"}))
        self.assertEqual(called,[])
        ns["_task_active"]=lambda:False
        self.assertEqual(guard({"mission_id":"m"}),"ok")
        self.assertEqual(called,[{"mission_id":"m"}])

    def test_managed_profile_install_and_idempotence(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);source=root/"plugins"/"rover_control";source.mkdir(parents=True)
            (source/"__init__.py").write_text("def register(ctx):\n    for name in TOOL_SCHEMAS: ctx.register_tool(handler=tool_impl)\n")
            (source/"tools.py").write_text("\n".join("def "+n+"(*args): pass" for n in
                       ("platform_get_status","platform_stop","_bridge_call","_ok","_error","_control_action",
                        "mission_create","mission_start","mission_pause","mission_resume","mission_cancel"))+"\n"+'def guarded_handler(name,handler):\n    def wrapped(args,**kw):\n        if name in ("arm_stop","robot_stop","platform_stop","mission_pause","mission_cancel","arm_task_cancel"):\n            return handler(args,**kw)\n        return handler(args,**kw)\n    return wrapped\n'.lstrip())
            (source/"schemas.py").write_text("TOOL_SCHEMAS="+repr({
                name:{"name":name,"parameters":{"type":"object","properties":{},"required":[]}}
                for name in ("mission_create","mission_start","mission_pause","mission_resume","mission_cancel")
            })+"\n")
            for role in setup.ROLES:
                home=root/"profiles"/role;adapter=home/"plugins"/"robot-role-tools";adapter.mkdir(parents=True)
                (home/".robot-team-real.json").write_text(json.dumps({"role":role}))
                (home/"config.yaml").write_text("key: KEEP\n")
                (home/"SOUL.md").write_text("Role guidance\n\n"+setup.STAGE+"\n")
                (adapter/"role.json").write_text(json.dumps({"role":role,"toolset":"robot_role_tools",
                     "sources":[{"plugin":"rover_control","path":str(source),"tools":["mission_get_progress"]+(["mission_cancel","mission_delete"] if role=="robot-operator" else [])}]}))
                (adapter/"plugin.yaml").write_text(yaml.safe_dump({"name":"robot-role-tools","provides_tools":["mission_get_progress"]}))
            edits=setup.planned_changes(root)
            self.assertTrue(edits)
            backup=setup.apply(root,edits)
            self.assertTrue(backup.is_dir())
            for role,extra in setup.ROLES.items():
                home=root/"profiles"/role
                self.assertEqual((home/"config.yaml").read_text(),"key: KEEP\n")
                plan=json.loads((home/"plugins"/"robot-role-tools"/"role.json").read_text())
                self.assertEqual(plan["sources"][0]["tools"],["mission_get_progress"]+extra)
                self.assertIn(setup.BEGIN,(home/"SOUL.md").read_text())
            self.assertEqual(setup.planned_changes(root),{})
            ast.parse((source/"tools.py").read_text())
            schema_ns={}
            exec((source/"schemas.py").read_text(),schema_ns)
            self.assertIn("mission_delete",schema_ns["TOOL_SCHEMAS"])
            self.assertIn("expected_mission_id",schema_ns["TOOL_SCHEMAS"]["mission_create"]["parameters"]["properties"])


if __name__=="__main__":
    unittest.main()
