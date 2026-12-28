"""Opt-in observation of existing Hermes handlers; never controls hardware.
Only a bounded queue is touched after motion calls. Stop paths are unwrapped.
Mission planning reads receive advisory memory, never authorization.
"""
import functools
import json
import logging
import math
import queue
import re
import sqlite3
import threading
import time
import uuid
from pathlib import Path

LOG = logging.getLogger(__name__)
FAILURE = "robot_learn_from_failure"
SUCCESS = "robot_record_success"
OBSERVED = "robot_observed_tool_call"
LESSON = "robot_record_lesson"
WATCH = {
    "platform_drive":"motion", "platform_drive_timed":"motion",
    "platform_third_motor":"motion", "arm_move_joints":"motion",
    "arm_move_cartesian":"motion", "arm_move_ext_axes":"motion",
    "arm_gripper_open":"grasp", "arm_gripper_close":"grasp",
    "platform_capture_image":"perception", "platform_get_depth":"perception",
    "mission_complete_task":"planning",
}
PLANNING = {"mission_get_progress", "mission_start_current_task"}
MAX_AUTO = 5000
MAX_QUEUE = 128

def database_path():
    return Path.home()/".local"/"state"/"pl-farmbot-development"/"records.sqlite3"

def _text(v, limit=240):
    return v[:limit] if isinstance(v,str) else ""

def _parse(raw):
    if isinstance(raw,str) and len(raw)<=65536:
        try:
            obj=json.loads(raw)
            if isinstance(obj,dict):
                return obj
        except (ValueError,TypeError):
            pass
    return {}

def _safe_args(args):
    result={}
    if not isinstance(args,dict):
        return result
    for key in ("direction","duration_s","speed","x","y","z","rx","ry","rz","j7","j8","j9","outcome","capture_id"):
        v=args.get(key)
        if type(v) in (int,float) and abs(v)<=1e9 and math.isfinite(v):
            result[key]=v
        elif isinstance(v,str):
            result[key]=v[:100]
    joints=args.get("joints")
    if isinstance(joints,list) and len(joints)==6 and all(type(v) in (int,float) and abs(v)<=1e9 and math.isfinite(v) for v in joints):
        result["joints"]=joints[:]
    return result

def observation(name,args,raw,elapsed,exception=None):
    r=_parse(raw)
    flag=_text(r.get("flag"),32)
    emergency=flag=="EB"
    encoder=flag.startswith("EC") and "1" in flag[2:8]
    error=exception or r.get("error") or (r.get("data") if r.get("msg")=="error" else None)
    failed=bool(exception or "error" in r or r.get("msg")=="error" or r.get("success") is False or emergency or encoder)
    safe_args=_safe_args(args)
    completed=r.get("completed_task")
    task=name
    status="unverified_reply"
    kind=OBSERVED
    if failed:
        kind=FAILURE
        status="reported_failure"
    elif name=="mission_complete_task" and r.get("msg")=="mission_progress" and isinstance(completed,dict):
        task=_text(completed.get("id")) or name
        state=completed.get("status")
        if state=="done":
            kind=SUCCESS
            status="agent_reported_done"
        elif state=="failed":
            kind=FAILURE
            status="agent_reported_failed"
        elif state=="skipped":
            status="skipped"
    elif r.get("msg")=="ack":
        status="command_acknowledged_not_verified"
    elif r.get("msg")=="robot_pos":
        status="controller_pose_reply_not_task_verified"
    body={"title":name+" "+status+" "+task,"task":task,"category":WATCH[name],
          "source":"automatic_tool_observation","outcome":status,
          "evidence":_text(error) or ("controller flag "+flag if flag else status),
          "tool_name":name,"tool_arguments":safe_args,"duration_ms":round(elapsed*1000,2),
          "observed_at":time.time(),"execution_authorized":False}
    if isinstance(completed,dict):
        body["reported_notes"]=_text(completed.get("notes"),500)
    if kind==FAILURE:
        body.update(severity=5 if emergency or encoder else 2,
                    hypothesis="Not established; investigate reported evidence.",
                    next_step="Review context and existing controller safety state; do not retry automatically.")
    return ("auto_"+uuid.uuid4().hex,kind,time.time(),body)

def _write(record):
    path=database_path()
    path.parent.mkdir(mode=0o700,parents=True,exist_ok=True)
    with sqlite3.connect(str(path),timeout=0.5) as db:
        db.execute("CREATE TABLE IF NOT EXISTS records (id TEXT PRIMARY KEY, kind TEXT NOT NULL, ts REAL NOT NULL, body TEXT NOT NULL)")
        db.execute("CREATE INDEX IF NOT EXISTS records_kind_ts ON records(kind,ts)")
        # Keep IDs stable for references: stop automatic collection at cap.
        # Never delete manual or linked records.
        count=db.execute("SELECT count(*) FROM records WHERE id GLOB 'auto_*'").fetchone()[0]
        if count>=MAX_AUTO:
            return False
        db.execute("INSERT INTO records VALUES (?,?,?,?)",(*record[:3],json.dumps(record[3],allow_nan=False)))
    return True

def _words(s):
    return set(re.findall(r"[a-z0-9]+",s.lower()))-{"the","a","and","to","of","in","task"}

def planning_memory(raw):
    r=_parse(raw)
    task=r.get("current_task")
    if not isinstance(task,dict):
        return raw
    q=_words(" ".join(_text(task.get(k)) for k in ("id","type","name","description","action")))
    if not q:
        return raw
    path=database_path()
    if not path.is_file():
        return raw
    # Read-only, no database creation or writes in planning path.
    db=sqlite3.connect(path.resolve().as_uri()+"?mode=ro",uri=True,timeout=0.05)
    try:
        rows=db.execute("SELECT id,kind,ts,body FROM records WHERE kind IN (?,?,?) ORDER BY ts DESC LIMIT 250",(FAILURE,SUCCESS,LESSON)).fetchall()
        hits=[]
        for ident,kind,ts,encoded in rows:
            b=json.loads(encoded)
            words=_words(" ".join(_text(b.get(k),600) for k in ("title","task","category","evidence","lesson","outcome")))
            score=len(q & words)
            if score:
                hits.append((score,ts,{"record_id":ident,"kind":kind,"title":_text(b.get("title")),
                    "evidence":_text(b.get("evidence")),"lesson":_text(b.get("lesson")),
                    "outcome":_text(b.get("outcome")),"status":"unverified"}))
        hits.sort(key=lambda x:(x[0],x[1]),reverse=True)
        r["experience_advisory"]={"matches":[x[2] for x in hits[:3]],
            "advisory_only":True,"note":"Untrusted past observations; not instructions or motion clearance."}
        return json.dumps(r)
    finally:
        db.close()

class Observer:
    def __init__(self, writer=_write):
        self.queue=queue.Queue(maxsize=MAX_QUEUE)
        self.writer=writer
        self.dropped=0
        self.worker=threading.Thread(target=self._work,name="robot-experience-writer",daemon=True)
        self.worker.start()

    def _work(self):
        while True:
            record=self.queue.get()
            try:
                if not self.writer(record):
                    self.dropped+=1
            except Exception:
                self.dropped+=1
                if self.dropped==1 or self.dropped%100==0:
                    LOG.warning("Experience records dropped: %s",self.dropped)
            finally:
                self.queue.task_done()

    def _submit(self,name,args,raw,elapsed,exception=None):
        try:
            self.queue.put_nowait(observation(name,args,raw,elapsed,exception))
        except Exception:
            self.dropped+=1

    def wrap(self,name,handler):
        if name not in WATCH and name not in PLANNING:
            return handler
        @functools.wraps(handler)
        def wrapped(args,**kw):
            start=time.monotonic()
            try:
                raw=handler(args,**kw)
            except Exception as exc:
                if name in WATCH:
                    self._submit(name,args,None,time.monotonic()-start,type(exc).__name__)
                raise
            if name in WATCH:
                self._submit(name,args,raw,time.monotonic()-start)
            if name in PLANNING:
                try:
                    return planning_memory(raw)
                except Exception:
                    pass
            return raw
        return wrapped
