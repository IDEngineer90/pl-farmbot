"""Proposal-only tools. All agent input is untrusted data, never executable."""
import json
import math
import os
import platform
import sqlite3
import time
import uuid
from pathlib import Path
from .schemas import TOOL_SCHEMAS
from . import experience, task_hooks

def _connect():
    # Separate from repository and live controller state.
    directory = Path.home() / ".local" / "state" / "pl-farmbot-development"
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    db = sqlite3.connect(str(directory / "records.sqlite3"), timeout=5)
    db.execute("CREATE TABLE IF NOT EXISTS records (id TEXT PRIMARY KEY, kind TEXT NOT NULL, ts REAL NOT NULL, body TEXT NOT NULL)")
    db.execute("CREATE INDEX IF NOT EXISTS records_kind_ts ON records(kind,ts)")
    return db

def _validate(name, args):
    spec = TOOL_SCHEMAS[name]["parameters"]
    props = spec["properties"]
    if not isinstance(args, dict) or set(args) - set(props) or set(spec["required"]) - set(args):
        raise ValueError("Invalid or missing arguments")
    for key, val in args.items():
        p = props[key]
        t = p["type"]
        if t == "string":
            if not isinstance(val, str) or not val.strip() or len(val) > p.get("maxLength", 12000):
                raise ValueError("Invalid text: " + key)
        elif t in ("integer", "number"):
            if type(val) not in (int, float) or (t == "integer" and type(val) != int) or not math.isfinite(val) or not p.get("minimum", 0) <= val <= p.get("maximum", 1e9):
                raise ValueError("Invalid number: " + key)
        elif t == "boolean":
            if type(val) is not bool:
                raise ValueError("Invalid boolean: " + key)
        elif t == "array":
            if not isinstance(val, list) or not val or len(val) > 50 or any(not isinstance(x, str) or not x.strip() or len(x) > 12000 for x in val):
                raise ValueError("Invalid array: " + key)
        if "enum" in p and val not in p["enum"]:
            raise ValueError("Invalid option: " + key)
    if args.get("successes", 0) > args.get("trials", 0):
        raise ValueError("Successes exceed trials")
    if len(json.dumps(args)) > 100000:
        raise ValueError("Record too large")

def _inspect():
    result = {"host": {"architecture": platform.machine(), "cpu_count": os.cpu_count()}, "battery": None, "motion_authorized": False}
    project = os.environ.get("ROVER_PROJECT_DIR")
    if project:
        try:
            with (Path(project) / "battery_state.json").open() as f:
                raw = json.load(f)
            age = time.time() - float(raw["last_reading_ts"])
            if not math.isfinite(age):
                raise ValueError("Invalid timestamp")
            result["battery"] = {k:raw.get(k) for k in ("soc_percent","voltage_v","current_a","power_w","cell_temp_c","bms_temp_c","charge_state")}
            result["battery"].update({"reading_age_s": round(age, 1), "stale": not 0 <= age <= 30})
        except (OSError, ValueError, TypeError, KeyError):
            result["battery_unavailable"] = True
    try:
        with open("/proc/meminfo") as f:
            for line in f:
                if line.startswith(("MemTotal:", "MemAvailable:")):
                    key, value = line.split(":", 1)
                    result["host"][key + "_kb"] = int(value.split()[0])
    except (OSError, ValueError):
        pass
    return result

def _dispatch(name, args):
    _validate(name, args)
    if name == "robot_inspect_self":
        return _inspect()
    if name == "robot_evaluate_task_cost":
        energy = args["energy_wh"] / 1000 * args["electricity_usd_kwh"]
        labor = args["minutes"] / 60 * args["time_usd_hour"]
        return {"energy_usd":round(energy, 4), "time_usd":round(labor, 4), "wear_usd":args["wear_usd"], "total_usd":round(energy + labor + args["wear_usd"], 4), "estimated":True}
    db = _connect()
    try:
        with db:
            if name == task_hooks.BEFORE:
                return task_hooks.before_task(db,args)
            if name == task_hooks.AFTER:
                return task_hooks.after_task(db,args,_inspect)
            if name == task_hooks.IDLE:
                return task_hooks.on_idle(db,_inspect)
            if name == "robot_list_open_tasks":
                task_hooks._schema(db)
                rows=db.execute("SELECT t.id,t.started,r.body FROM task_runs t JOIN records r ON r.id=t.id WHERE t.finished IS NULL ORDER BY t.started LIMIT 32")
                return {"open_tasks":[{"task_run_id":i,"started":ts,"task":json.loads(b)["task"][:300]} for i,ts,b in rows],"execution_authorized":False}
            if name in ("robot_find_similar_failures", "robot_retrieve_experience"):
                return experience.retrieve(db,args,name=="robot_find_similar_failures")
            if name in ("robot_analyze_failure_patterns","robot_prioritize_improvements"):
                return experience.patterns(db,args)
            if name == "robot_get_experience_record":
                row = db.execute("SELECT id,kind,ts,body FROM records WHERE id=?", (args["record_id"],)).fetchone()
                if not row:
                    raise ValueError("Unknown record_id")
                return {"record_id":row[0],"kind":row[1],"ts":row[2],"body":json.loads(row[3]),"status":"unverified","execution_authorized":False}
            if name == "robot_list_development_records":
                kind = args.get("kind")
                limit = args.get("limit", 20)
                if kind is not None and kind not in TOOL_SCHEMAS and kind != "robot_observed_tool_call":
                    raise ValueError("Unknown record kind")
                if kind:
                    rows = db.execute("SELECT id,kind,ts,body FROM records WHERE kind=? ORDER BY ts DESC LIMIT ?", (kind,limit))
                else:
                    rows = db.execute("SELECT id,kind,ts,body FROM records ORDER BY ts DESC LIMIT ?", (limit,))
                # Keep list output bounded; detailed source remains inert on disk.
                return {"records":[{"id":r[0],"kind":r[1],"ts":r[2],"title":json.loads(r[3]).get("title",""),"status":"unverified"} for r in rows]}
            if "record_id" in args:
                parent = db.execute("SELECT kind FROM records WHERE id=?", (args["record_id"],)).fetchone()
                if not parent:
                    raise ValueError("Unknown record_id")
                expected = {"robot_test_tool":("robot_develop_tool",),"robot_evaluate_skill":("robot_create_skill",),
                            "robot_generate_hypothesis":(experience.FAILURE,),
                            "robot_create_experiment":(experience.FAILURE,"robot_generate_hypothesis"),
                            "robot_compare_experiment_results":(experience.EXPERIMENT,),
                            "robot_record_lesson":(experience.COMPARISON,)}.get(name)
                if expected and parent[0] not in expected:
                    raise ValueError("Incorrect parent record kind")
            if "capture_id" in args:
                context = db.execute("SELECT kind FROM records WHERE id=?", (args["capture_id"],)).fetchone()
                if not context or context[0] != "robot_capture_failure_context":
                    raise ValueError("Unknown failure context record")
            payload = dict(args)
            if name == "robot_capture_failure_context":
                payload["snapshot"] = experience.capture(_inspect,args.get("window_seconds",120))
            if name == "robot_compare_experiment_results":
                payload["comparison"] = experience.comparison(args)
            if "trials" in args:
                payload["success_rate"] = args["successes"] / args["trials"]
            record_id = uuid.uuid4().hex
            db.execute("INSERT INTO records VALUES (?,?,?,?)", (record_id,name,time.time(),json.dumps(payload,allow_nan=False)))
            result = {"record_id":record_id,"status":"pending_human_review" if name == "robot_request_approval" else "recorded_unverified","execution_authorized":False}
            if "success_rate" in payload:
                result["success_rate"] = payload["success_rate"]
            if name == "robot_capture_failure_context":
                result["snapshot"] = payload["snapshot"]
            if name == "robot_compare_experiment_results":
                result.update(payload["comparison"])
            if name == "robot_record_lesson":
                result["status"] = "pending_independent_review"
            if name == "robot_manage_budget":
                # Decimal accounting is intentionally deferred; these are unverified estimates.
                totals = {"income":0.0,"expense":0.0}
                for (body,) in db.execute("SELECT body FROM records WHERE kind=?", (name,)):
                    item = json.loads(body)
                    totals[item["kind"]] += item["amount_usd"]
                result["unverified_ledger_usd"] = {**totals,"net":round(totals["income"]-totals["expense"],2)}
            return result
    finally:
        db.close()

def _handler(name):
    def handler(args, **kw):
        try:
            return json.dumps(_dispatch(name, args), allow_nan=False)
        except (ValueError, TypeError, OSError, OverflowError, sqlite3.Error, KeyError) as exc:
            return json.dumps({"error":str(exc),"execution_authorized":False})
    handler.__name__ = name
    return handler

for _name in TOOL_SCHEMAS:
    globals()[_name] = _handler(_name)
