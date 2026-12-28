"""PL-side short directional commands. All methods run under PL's serial lock."""

import json
import os
import secrets
import threading
import time
from localization_producer import runtime


class MotionWindow:
    def __init__(self, lock, halt, write):
        self.lock, self.halt, self.write = lock, halt, write
        self.deadline = 0.0
        self.timer = self.owner = None
        self.invalidate()

    def invalidate(self):
        self.active_native = None
        self.epoch = secrets.token_hex(16)
        self.owner = None
        if self.timer:
            self.timer.cancel()
            self.timer = None

    def expire(self, ticket):
        with self.lock:
            if self.timer and self.ticket == ticket:
                self.halt("phase4_watchdog")

    def step(self, ticket, safe, native_guard=None):
        normal = os.getenv("ROVER_PHASE4_LIVE") == "1"
        survey = os.getenv("ROVER_FIRST_MAP_LIVE") == "1"
        if normal == survey:
            raise PermissionError("select exactly one reviewed PL motion mode")
        # Only the local task executor creates the short-lived, single-use
        # ticket. The HTTP caller cannot supply motor commands or duration.
        path = runtime() / "motion_ticket.json"
        doc = json.loads(path.read_text())
        if not secrets.compare_digest(doc["ticket"], ticket):
            raise ValueError("invalid motion ticket")
        path.unlink()
        code = doc["code"]
        first = doc.get("first_map") is True
        if (
            first != survey
            or (first and (not doc.get("native_session") or native_guard is None))
            or (self.owner and time.monotonic() >= self.deadline)
            or self.epoch != doc["epoch"]
            or self.owner not in (None, doc["run_id"])
            or code not in ("L", "R", "F", "S")
            or not 0 <= time.monotonic() - doc["issued"] <= 0.15
            or (doc.get("native_session") and native_guard is None)
            or (native_guard is not None and not native_guard(doc))
            or not safe()
        ):
            self.halt("phase4_interlock")
            raise ValueError("expired or unsafe navigation request")
        if self.timer:
            self.timer.cancel()
        self.active_native = doc if code!="S" and doc.get("native_session") else None
        self.ticket = ticket
        self.owner = doc["run_id"]
        self.deadline = time.monotonic() + 0.30
        self.timer = threading.Timer(0.30, self.expire, args=(ticket,))
        self.timer.daemon = True
        self.timer.start()
        try:
            self.write(code)
        except Exception:
            self.halt("phase4_write_error")
            raise
        if code == "S":
            self.timer.cancel()
            self.timer = self.owner = None
        return {"msg": "ack"}
