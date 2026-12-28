"""One opt-in recorder per controller. Never open hardware or request extra captures."""

from functools import wraps
import json
import math
import os
from pathlib import Path
import queue
import re
import shutil
import threading
import time

from . import store

ACTIVE = None
POSE = "timestamp verified tracking_ok map_id sequence x_m y_m z_m yaw_deg position_error_m odom_xy_m distance_travelled_m rotation_travelled_deg".split()
POWER = "last_reading_ts soc_percent voltage_v current_a power_w remaining_ah".split()
ARGS = "joint joints degrees speed direction duration_s x y z rx ry rz j7 j8 j9 clearance_m distance_m tolerance_m max_speed_mps dry_run pattern position object mode angle_deg candidate_index".split()
RESULT = "msg success ok flag state status reason error capture_id frame_id width height joints pose ext_axes depth_m distance_m clearance_m blocked observation_id memory_id scan_id run_id emitted_pulses estimated_m measured_wall_delta_m verification safe safe_distance_m wall_depth_m expected_pose gripper_state index".split()
SECRET = re.compile(
    r"(?i)bearer\s+\S+|(?:password|secret|token|api[_-]?key|authorization)\s*[:=]\s*\S+|[A-Za-z0-9_-]{40,}"
)


def clean(text):
    return SECRET.sub("[redacted]", text[:1000])


def subset(obj, names):
    result = {}
    for k in names:
        v = obj.get(k)
        if isinstance(v, str):
            result[k] = clean(v)[:160]
        elif type(v) is bool or (type(v) in (int, float) and math.isfinite(v)):
            result[k] = v
        elif (
            isinstance(v, (list, tuple))
            and len(v) <= 16
            and all(type(x) in (float, int) and math.isfinite(x) for x in v)
        ):
            result[k] = list(v)
    return result


def read(path, fields, stamp, max_age, now):
    try:
        with path.open("rb") as f:
            obj = json.loads(f.read(65536))
        age = now - obj[stamp]
        if not 0 <= age <= max_age:
            return None
        return subset(obj, fields)
    except (ValueError, TypeError, KeyError, AttributeError, OSError):
        return None


def archive(root, data):
    # Only called with controller-owned paths produced by scan_tools.capture.
    meta = dict(data)
    for field, suffix in (("rgb", ".jpg"), ("depth", ".png")):
        src = Path(meta.pop(field))
        with src.open("rb") as f:
            blob = f.read(8 * 1024 * 1024 + 1)
        sha = store.digest(blob)
        if not 0 < len(blob) <= 8 * 1024 * 1024 or sha != meta["sha256"][suffix]:
            raise ValueError("bad scan checksum or size")
        rel = "media/" + sha + suffix
        dest = root / rel
        dest.parent.mkdir(mode=0o700, exist_ok=True)
        if not dest.exists():
            tmp = dest.with_suffix("." + store.uid())
            try:
                tmp.write_bytes(blob)
                tmp.replace(dest)
            finally:
                tmp.unlink(missing_ok=True)
        meta[field] = rel
    return meta


def emit(kind, **data):
    # Internal hook, never called with a ticket or control token.
    try:
        if ACTIVE is not None:
            ACTIVE.submit(kind, data, ts=data.get("captured_at") if kind == "frame" else None)
    except Exception:
        pass


class Recorder:
    def __init__(self, root, runtime, project, max_steps=1000000):
        self.root, self.runtime, self.project = map(Path, (root, runtime, project))
        store.init(self.root)
        self.limit = max_steps
        self.inflight = 0
        self.active = None
        self.lost = 0
        self.lock = threading.Lock()
        self.admin = threading.Lock()
        self.pending = queue.Queue(256)
        self.sensors = {}
        self.worker = threading.Thread(target=self._write, daemon=True, name="farmbot-data")
        self.worker.start()

    def start(self, task, cohort, source, hardware):
        with self.admin, store.db(self.root, True) as con:
            if con.execute("SELECT 1 FROM training_episodes WHERE finished IS NULL").fetchone():
                raise ValueError("finish active episode or recover interrupted recording offline")
            if con.execute("SELECT count(*) FROM training_steps").fetchone()[0] >= self.limit:
                raise ValueError("training archive full")
            ident = store.uid()
            metadata = store.encode(
                {
                    "configuration": hardware,
                    "robot": os.getenv("ROBOT_ID", "farmbot"),
                    "revision": os.getenv("ROBOT_TRAINING_REVISION", "unknown"),
                }
            )
            hw = store.digest(metadata.encode())
            con.execute("INSERT OR IGNORE INTO hardware_configurations VALUES(?,?)", (hw, metadata))
            con.execute(
                "INSERT INTO training_episodes(id,task,cohort,source,hardware,started) VALUES(?,?,?,?,?,?)",
                (ident, clean(task), clean(cohort), source, hw, time.time()),
            )
            con.commit()
            with self.lock:
                self.lost = 0
                self.active = ident
            return {"episode_id": ident}

    def finish(self, episode_id, outcome, evidence):
        with self.admin:
            with self.lock:
                if self.active != episode_id:
                    raise ValueError("wrong active episode")
                if self.inflight:
                    raise ValueError("a recorded tool is still running")
                self.active = None
            self.pending.join()
            store.close(self.root, episode_id, outcome, clean(evidence), self.lost)
            return dict(episode_id=episode_id, dropped=self.lost, reported=outcome, reviewed=False)

    def submit(self, kind, data, episode=None, ts=None):
        with self.lock:
            if self.active is None or (episode is not None and episode != self.active):
                return None
            key = store.uid()
            try:
                self.pending.put_nowait((self.active, ts or time.time(), kind, data, key))
                return key
            except queue.Full:
                self.lost += 1
                return None

    def _sample(self):
        episode = self.active
        if episode is None:
            self.sensors = {}
            return
        now = time.time()
        for field, path, fields, stamp, age in [
            ("pose", self.runtime / "localization.json", POSE, "timestamp", 0.5),
            ("power", self.project / "battery_state.json", POWER, "last_reading_ts", 15),
        ]:
            val = read(path, fields, stamp, age, now)
            if val and (episode, val[stamp]) != self.sensors.get(field):
                self.sensors[field] = (episode, val[stamp])
                self.submit("sensor", {field: val}, episode, val[stamp])

    def _write(self):
        poll = 0
        while True:
            if time.monotonic() >= poll:
                poll = time.monotonic() + 0.2
                try:
                    self._sample()
                except Exception:
                    self.lost += 1
            try:
                item = self.pending.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                if item is None:
                    return
                episode, ts, kind, data, key = item
                with store.db(self.root, True) as con:
                    count = con.execute(
                        "SELECT coalesce(max(rowid),0) FROM training_steps"
                    ).fetchone()[0]
                    if count >= self.limit:
                        raise ValueError("limit")
                    if shutil.disk_usage(self.root).free < 256 * 1024 * 1024:
                        raise ValueError("low disk reserve")
                    if kind == "frame":
                        data = archive(self.root, data)
                    if kind == "drive":
                        data["pose"] = subset(data.get("pose") or {}, POSE)
                    if kind == "task":
                        data["reason"] = clean(str(data.get("reason", "")))
                        data["failed"] = str(data["state"]).lower() in (
                            "failed",
                            "stopped",
                            "needs_help",
                            "cancelled",
                        )
                    if kind == "tool":
                        data = result_record(data)
                    if kind in ("tool", "task", "drive"):
                        data["before"] = store.nearby(con, episode, ts)
                    store.add_event(con, episode, ts, kind, data, key)
            except Exception:
                self.lost += 1
            finally:
                self.pending.task_done()

    def wrap(self, name, handler):
        if any(
            key in name
            for key in ("stop", "pause", "cancel", "release", "maintenance", "control", "approve")
        ):
            return handler

        @wraps(handler)
        def observe(args, **kw):
            with self.lock:
                episode = self.active
                if episode is not None:
                    self.inflight += 1
            if episode is None:
                return handler(args, **kw)
            ts = time.time()
            reply = error = None
            try:
                reply = handler(args, **kw)
                return reply
            except Exception as exc:
                error = type(exc).__name__
                raise
            finally:
                try:
                    safe = subset(args, ARGS)
                    self.submit(
                        "tool",
                        dict(
                            tool=name,
                            arguments=safe,
                            arguments_filtered=safe != args,
                            raw=reply if isinstance(reply, str) and len(reply) <= 65536 else None,
                            exception=error,
                            ended=time.time(),
                        ),
                        episode,
                        ts,
                    )
                except Exception:
                    self.lost += 1
                finally:
                    with self.lock:
                        self.inflight -= 1

        return observe


def result_record(data):
    raw = data.pop("raw")
    try:
        obj = json.loads(raw)
        if not isinstance(obj, dict):
            obj = {}
    except (ValueError, TypeError):
        obj = {}
    failed = (
        data["exception"]
        or obj.get("error")
        or obj.get("msg") == "error"
        or obj.get("success") is False
        or obj.get("ok") is False
        or obj.get("verification") == "motion_mismatch"
        or str(obj.get("state", "")).lower()
        in ("failed", "stopped", "cancelled", "canceled", "interrupted", "needs_help")
        or obj.get("flag") == "EB"
        or "1" in str(obj.get("flag", ""))[2:8]
        and str(obj.get("flag", "")).startswith("EC")
    )
    result = subset(obj, RESULT + POSE)
    if data["tool"] in ("arm_task_step", "arm_get_task_status"):
        stages = obj.get("completed")
        if isinstance(stages, list) and stages and isinstance(stages[-1], dict):
            result["last_stage"] = subset(stages[-1], ("action", "index", "time"))
    data["reply_available"] = bool(obj)
    if "error" in result:
        result["error"] = "reported_error"
    if obj.get("msg") == "error":
        result["category"] = "bridge_error"
    return dict(
        **data,
        result=result,
        failed=bool(failed or data["tool"] == "robot_localize" and obj.get("verified") is False),
        verified=False
    )
