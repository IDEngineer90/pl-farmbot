"""Task lifecycle and planning-only idle hooks. No hardware or agent execution."""
import json
import math
import os
import time
import uuid
import threading
import logging
from pathlib import Path
from . import experience

LOG = logging.getLogger(__name__)
BEFORE = "robot_before_task"
AFTER = "robot_after_task"
IDLE = "robot_on_idle"
QUIET_SECONDS = 300
IDLE_COOLDOWN = 900
MAX_ACTIVE = 32
MAX_IDLE_RECORDS = 1000
_worker_lock = threading.Lock()
_worker = None

def _schema(db):
    db.execute("CREATE TABLE IF NOT EXISTS task_runs (id TEXT PRIMARY KEY, started REAL NOT NULL, finished REAL, result_id TEXT)")
    db.execute("CREATE INDEX IF NOT EXISTS task_runs_finished ON task_runs(finished)")

def _insert(db, kind, body, ident=None):
    ident = ident or uuid.uuid4().hex
    db.execute("INSERT INTO records VALUES (?,?,?,?)",
               (ident,kind,time.time(),json.dumps(body,allow_nan=False)))
    return ident

def before_task(db,args):
    # Caller opens the transaction. Do not allow observations to grant permission.
    _schema(db)
    db.execute("BEGIN IMMEDIATE")
    if db.execute("SELECT count(*) FROM task_runs WHERE finished IS NULL").fetchone()[0] >= MAX_ACTIVE:
        raise ValueError("Too many open task runs; reconcile existing runs")
    try:
        memory=experience.retrieve(db,{"query":args["task"],"limit":5})
    except ValueError:
        memory={"matches":[],"advisory_only":True,"execution_authorized":False}
    ident=uuid.uuid4().hex
    body=dict(args,title=args["task"],source="explicit_task_hook",
              experience_ids=[m["record_id"] for m in memory["matches"]],
              execution_authorized=False)
    _insert(db,BEFORE,body,ident)
    db.execute("INSERT INTO task_runs(id,started) VALUES (?,?)",(ident,time.time()))
    return {"task_run_id":ident,"experience":memory,"status":"recorded_open",
            "execution_authorized":False}

def after_task(db,args,inspect):
    _schema(db)
    db.execute("BEGIN IMMEDIATE")
    ident=args["task_run_id"]
    run=db.execute("SELECT started,finished,result_id FROM task_runs WHERE id=?",(ident,)).fetchone()
    if not run:
        raise ValueError("Unknown task_run_id")
    if run[1] is not None:
        return {"task_run_id":ident,"result_id":run[2],"status":"already_closed","execution_authorized":False}
    row=db.execute("SELECT body FROM records WHERE id=? AND kind=?",(ident,BEFORE)).fetchone()
    if not row:
        raise ValueError("Task start record missing")
    start=json.loads(row[0])
    outcome=args["outcome"]
    kind={"success":experience.SUCCESS,"failure":experience.FAILURE}.get(outcome,AFTER)
    body=dict(args,title=start["task"],task=start["task"],expected=start.get("expected",""),
              source="explicit_task_hook",duration_s=max(0,time.time()-run[0]),
              execution_authorized=False,verification="agent_reported_not_independently_verified")
    for key in ("model","skill_version","category"):
        if key in start:
            body[key]=start[key]
    if kind==experience.FAILURE:
        body.update(hypothesis="Not established",next_step="Review evidence; do not automatically retry.",
                    severity=args.get("severity",2))
        # A read-only snapshot, no new camera or controller calls.
        body["snapshot"]=experience.capture(inspect)
    result_id=_insert(db,kind,body)
    db.execute("UPDATE task_runs SET finished=?,result_id=? WHERE id=?",(time.time(),result_id,ident))
    return {"task_run_id":ident,"result_id":result_id,"status":"recorded_closed",
            "outcome":outcome,"execution_authorized":False}

def _read_mission():
    project=os.environ.get("ROVER_PROJECT_DIR")
    if not project:
        return "unknown"
    try:
        path=Path(project)/"mission_state.json"
        with path.open("rb") as f:
            data=f.read(1048577)
        if len(data)>1048576:
            return "unknown"
        state=json.loads(data)
        status=state.get("mission_status")
        if status in ("completed","cancelled"):
            return status
        if status=="not_started" and state.get("tasks")==[]:
            return "empty"
        return "busy_or_pending"
    except (OSError,ValueError,AttributeError):
        return "unknown"

def on_idle(db,inspect,now=None):
    now=time.time() if now is None else now
    _schema(db)
    db.execute("BEGIN IMMEDIATE")
    result={"status":"not_eligible","execution_authorized":False,
            "physical_idle_verified":False,"opportunities":[]}
    def blocked(reason):
        return dict(result,reason=reason)
    if db.execute("SELECT 1 FROM task_runs WHERE finished IS NULL LIMIT 1").fetchone():
        return blocked("open_task_run")
    mission=_read_mission()
    if mission not in ("completed","cancelled","empty"):
        return blocked("mission_busy_pending_or_unknown")
    battery=inspect().get("battery")
    soc=battery.get("soc_percent") if isinstance(battery,dict) else None
    if not isinstance(battery,dict) or battery.get("stale") is not False or type(soc) not in (int,float) or not math.isfinite(soc) or not 20<soc<=100:
        return blocked("battery_unknown_stale_or_at_reserve")
    # Last observed activity, including command ACKs, not proof of stillness.
    last=db.execute("SELECT max(ts) FROM records WHERE id GLOB 'auto_*' OR kind IN (?,?,?,?)",
                    (BEFORE,AFTER,experience.SUCCESS,experience.FAILURE)).fetchone()[0]
    if last is not None and now-last<QUIET_SECONDS:
        return blocked("recent_observed_activity")
    # Also defer after recent platform logs, even if observation queue is behind.
    project=os.environ.get("ROVER_PROJECT_DIR")
    if project:
        try:
            if now-(Path(project)/"motion_log.jsonl").stat().st_mtime<QUIET_SECONDS:
                return blocked("recent_motion_log_activity")
        except OSError:
            pass
    count,latest=db.execute("SELECT count(*),max(ts) FROM records WHERE kind=?",(IDLE,)).fetchone()
    if count>=MAX_IDLE_RECORDS:
        return blocked("idle_record_limit_reached")
    if latest is not None and now-latest<IDLE_COOLDOWN:
        return blocked("cooldown")
    ranked=experience.patterns(db,{"days":7})["categories"]
    proposals=[]
    if ranked:
        top=ranked[0]
        proposals.append({"type":"review_failure_pattern","category":top["category"],
                          "reported_count":top["count"],"record_ids":top["examples"]})
    for ident,body in db.execute("SELECT id,body FROM records WHERE kind IN (?,?) ORDER BY ts DESC LIMIT 3",
                                  ("robot_discover_tasks","robot_find_business_opportunity")):
        b=json.loads(body)
        proposals.append({"type":"review_existing_opportunity","record_id":ident,
                          "title":str(b.get("title",""))[:200]})
    proposals.append({"type":"review_maintenance_and_skill_backlog"})
    body={"title":"Idle planning review","source":"idle_hook","opportunities":proposals,
          "battery_soc_percent":soc,"mission_state":mission,
          "physical_idle_verified":False,"execution_authorized":False}
    record_id=_insert(db,IDLE,body)
    return dict(result,status="planning_opportunities_recorded",record_id=record_id,
                opportunities=proposals)

def start_idle_monitor(connect,inspect):
    """Opt-in singleton per process; no agent wake-up, only advisory records."""
    global _worker
    with _worker_lock:
        if _worker is not None and _worker.is_alive():
            return
        def loop():
            # Wait a full interval before the first check.
            while True:
                time.sleep(60)
                try:
                    db=connect()
                    try:
                        with db:
                            on_idle(db,inspect)
                    finally:
                        db.close()
                except Exception:
                    LOG.warning("Idle planning check failed",exc_info=True)
        _worker=threading.Thread(target=loop,daemon=True,name="robot-idle-planning")
        _worker.start()
