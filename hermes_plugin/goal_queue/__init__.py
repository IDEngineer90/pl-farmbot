"""Optional Hermes goal-queue surface, never a physical command interface."""

import json
import os
from pathlib import Path
import sys

# Installed Hermes profiles must explicitly point to the original PL project.
# Do not load PL3.7, connect to the arm, or start a controller here.
TOOLS = {
    "goal_submit": {
        "name": "goal_submit",
        "description": "Queue a structured objective for the persistent coordinator. No motion authority is granted. A physical objective requires separate existing-executor review.",
        "parameters": {
            "type": "object",
            "properties": {
                "kind": {"type": "string", "enum": ["inspect", "gps_check", "waypoints", "goto_pose", "find", "pick", "plant"]},
                "params": {"type": "object", "description": "For waypoints: {waypoints:[{lat,lon,radius_m}]}; for goto_pose: {x_m,y_m,yaw_deg,map_id,max_speed_mps,tolerance_m}; for find/pick/plant: {object}; otherwise {}."},
                "priority": {"type": "integer", "minimum": 1, "maximum": 9}
            },
            "required": ["kind", "params"],
            "additionalProperties": False
        },
    },
    "goal_status": {
        "name": "goal_status",
        "description": "Read coordinator goal progress and outcome evidence, or recent goals if no goal_id supplied. Never dispatches motion.",
        "parameters": {
            "type": "object", "properties": {"goal_id": {"type": "string"}},
            "additionalProperties": False
        },
    },
}


def handler(name):
    def invoke(args, **kw):
        engine = None
        try:
            project = Path(os.environ["ROVER_PROJECT_DIR"]).resolve(strict=True)
            if not (project / "goal_coordinator.py").is_file():
                raise ValueError("goal_coordinator.py missing from original project")
            if str(project) not in sys.path:
                sys.path.insert(0, str(project))
            import goal_coordinator
            if Path(goal_coordinator.__file__).resolve() != project / "goal_coordinator.py":
                raise ValueError("unexpected goal coordinator module location")
            Coordinator, Observer = goal_coordinator.Coordinator, goal_coordinator.Observer
            runtime = Path(os.environ.get("ROVER_RUNTIME_DIR", str(project / ".robot_runtime"))).resolve()
            engine = Coordinator(runtime / "goal_coordinator" / "observe.sqlite3", Observer(), runtime)
            if name == "goal_submit":
                if set(args) - {"kind", "params", "priority"}:
                    raise ValueError("unexpected goal arguments")
                return json.dumps({"goal_id": engine.submit(args["kind"], args["params"], args.get("priority", 5)),
                                   "execution_authorized": False})
            if set(args) - {"goal_id"}:
                raise ValueError("unexpected status arguments")
            return json.dumps(engine.status(args.get("goal_id")), allow_nan=False)
        except Exception as exc:
            return json.dumps({"error": str(exc)[:400], "execution_authorized": False})
        finally:
            if engine:
                engine.close()
    return invoke


def register(ctx):
    for name, schema in TOOLS.items():
        ctx.register_tool(name=name, toolset="goal_coordinator", schema=schema, handler=handler(name))
