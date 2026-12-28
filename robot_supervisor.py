"""Single-owner Pi supervisor. Advisory only, with locally gated auxiliary recovery."""

import argparse
from contextlib import contextmanager
import datetime
import fcntl
import json
import logging
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import sys
import tempfile
import time
import uuid

from hermes_plugin.pi_supervisor import DESCRIPTIONS, RECOVERY, SERVICES, directory, request
import supervisor_observations as obs


def save(path, value):
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as f:
        try:
            json.dump(value, f, allow_nan=False)
            f.flush()
            os.fsync(f.fileno())
            os.replace(f.name, path)
        finally:
            Path(f.name).unlink(missing_ok=True)


@contextmanager
def lock(path):
    with path.open("a") as f:
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError(f"{path.name} busy")
        yield


def schedule(project, day):
    path = project / "supervisor_schedule.json"
    if not os.path.lexists(path):
        return []
    rows = obs.read(path).get("tasks")
    if not isinstance(rows, list) or len(rows) > 32:
        return None
    result = []
    for row in rows:
        if not isinstance(row, dict) or set(row) - {"title", "date", "priority"}:
            return None
        title = row.get("title")
        priority = row.get("priority", 5)
        if (
            not isinstance(title, str)
            or not 1 <= len(title.strip()) <= 120
            or type(priority) is not int
            or not 1 <= priority <= 9
        ):
            return None
        if "date" in row:
            try:
                if datetime.date.fromisoformat(row["date"]) != day:
                    continue
            except (ValueError, TypeError):
                return None
        result.append(dict(kind="review_objective", title=title, priority=priority))
    return sorted(result, key=lambda t: t["priority"])


def systemctl(action, service):
    # Fixed user manager, fixed commands and fixed non-controller units only.
    unit = SERVICES[service]
    command = {"state": ["show", "--property=ActiveState", "--value"], "restart": ["restart"]}[action]
    proc = subprocess.run(
        ["/usr/bin/systemctl", "--user", *command, unit],
        check=True,
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        timeout=3,
        text=True,
    )
    return proc.stdout.strip()


class Supervisor:
    def __init__(self, project, folder, boot_id):
        self.project = project
        self.folder = folder
        self.root = folder.parent
        folder.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.file = folder / "state.json"
        self.permit = folder / "permit.json"
        self.db = Path.home() / ".local/state/pl-farmbot-development/records.sqlite3"
        self.boot = boot_id
        self.data = {"proposals": [], "recovery": {}}
        if os.path.lexists(self.file):
            self.data = obs.read(self.file)
            if (
                not isinstance(self.data.get("current"), dict)
                or not isinstance(self.data.get("proposals"), list)
                or not isinstance(self.data.get("recovery"), dict)
                or not isinstance(self.data["current"].get("session"), str)
                or self.data["current"].get("mode") not in ("awake", "sleeping")
            ):
                raise ValueError("Invalid supervisor checkpoint. Inspect before restarting.")
        self.current = self.data.get("current", {})
        if self.current.get("boot") != boot_id or self.current.get("mode") != "sleeping":
            self.start()
        self.refresh()

    def start(self):
        if self.current:
            self.data["previous"] = self.current
        self.current = {
            "session": uuid.uuid4().hex,
            "boot": self.boot,
            "started": time.time(),
            "mode": "awake",
        }
        self.data["current"] = self.current
        self.permit.unlink(missing_ok=True)

    def refresh(self):
        self.history = obs.experience(self.db)
        self.context = obs.context(self.project, self.root, self.history)
        self.health = obs.health(self.project, self.root)
        self.health["experience_source"] = self.history["source"]
        day = datetime.date.today()
        tasks = schedule(self.project, day)
        faults = self.health["faults"]
        if self.context["unknown"]:
            faults.append("context")
        if self.context["review_required"]:
            faults.append("interrupted")
        if tasks is None:
            faults.append("schedule")
        sleeping = self.current["mode"] == "sleeping"
        self.status = "SLEEPING" if sleeping else "HOLD" if faults else "READY_FOR_REVIEW"
        reviews = [dict(kind="diagnose", issue=k, title=obs.CHECKS[k]) for k in faults]
        if self.context["mission_status"] == "not_started" and self.context["current_task"]:
            reviews.append(dict(kind="review_mission", title="Review pending mission with operator"))
        planned = reviews + (tasks or [])
        if self.history.get("failures"):
            planned.append(dict(kind="review_experience", title="Review reported failures"))
        self.plan = dict(
            date=str(day),
            items=[] if sleeping else planned,
            next_task=None if sleeping or not planned else planned[0],
            objectives_on_hold=bool(faults or sleeping),
        )
        summary = dict(
            status=self.status,
            faults=faults,
            date=str(day),
            context=self.context,
            map_id=self.health["location"].get("map_id"),
            next_task=self.plan["next_task"],
        )
        if self.current.get("summary") != summary:
            snapshot = {k: self.health[k] for k in ("observed_at", "battery", "location")}
            self.current.update(summary=summary, checkpoint=snapshot, updated=time.time())
            save(self.file, self.data)
            logging.info("Supervisor %s %s", self.status, ",".join(faults))

    def restore(self):
        return dict(
            previous=self.data.get("previous"),
            current=self.context,
            proposals=self.data["proposals"][-5:],
            recovery=self.data["recovery"],
            resume=False,
        )

    def propose(self):
        groups = self.history.get("failure_groups", [])
        if groups:
            group, count = groups[0]
            evidence = {
                "category": group,
                "reported_failures": count,
                "example_ids": self.history["example_failure_ids"],
            }
            test = {
                "motion": "Replay measured versus commanded travel and inject stalls in simulation.",
                "power": "Replay stale and below-reserve readings and verify that dispatch stays blocked.",
                "navigation": "Replay the route with stale poses, blocked cells and a changed map ID.",
                "communication": "Simulate missing acknowledgments and controller disconnects.",
                "perception": "Compare replayed frames under occlusion and missing depth.",
                "grasp": "Compare recorded grasp poses and outcomes in an offline fixture.",
            }.get(
                group,
                "Reproduce the reported failure on recorded inputs and compare against successful runs.",
            )
        elif self.health["faults"]:
            issue = self.health["faults"][0]
            evidence = {"issue": issue}
            test = obs.CHECKS[issue] + " Reproduce offline and test missing and recovered inputs."
        else:
            return {"proposal": None, "reason": "No failure evidence"}
        items = self.data["proposals"]
        for item in items:
            if item["evidence"] == evidence:
                return {"proposal": item, "created": False}
        item = dict(
            id=uuid.uuid4().hex,
            created=time.time(),
            status="needs_review",
            evidence=evidence,
            test_plan=test,
            acceptance="Verify the correction independently and rerun the regression suite.",
            deployed=False,
        )
        self.data["proposals"] = items[-49:] + [item]
        save(self.file, self.data)
        return {"proposal": item, "created": True}

    def recovery_check(self, service):
        state = systemctl("state", service)
        if state != "failed":
            raise ValueError("Only failed auxiliary units are eligible")
        self.refresh()
        epoch = self.health["platform"].get("motion_epoch")
        if (
            self.status != "READY_FOR_REVIEW"
            or not isinstance(epoch, str)
            or not epoch
            or os.path.lexists(self.root / "control.json")
            or self.history["source"] != "robot_development"
        ):
            raise ValueError("Need complete idle evidence, no control lease and readable task history")
        last = self.data["recovery"].get(service)
        if last and time.time() - last["timestamp"] < 300:
            raise ValueError("Recovery cooldown active")
        return dict(service=service, session=self.current["session"], epoch=epoch)

    def recover(self, service, execute):
        with lock(self.root / "action.lock"):
            expected = self.recovery_check(service)
            if not execute:
                return dict(preview=expected, permit_required=True, restarted=False)
            permit = obs.read(self.permit)
            self.permit.unlink(missing_ok=True)
            if permit.get("preview") != expected or not obs.fresh(permit.get("timestamp"), 45):
                raise ValueError("Fresh local operator approval required")
            record = {"timestamp": time.time(), "outcome": "unknown"}
            self.data["recovery"][service] = record
            save(self.file, self.data)
            systemctl("restart", service)
            state = systemctl("state", service)
            record["outcome"] = state
            save(self.file, self.data)
            return dict(service=service, unit_state=state, restarted=state == "active")

    def handle(self, name, args):
        if not isinstance(name, str) or name not in DESCRIPTIONS or not isinstance(args, dict):
            raise ValueError("Invalid tool request")
        if name == RECOVERY:
            service = args.get("service")
            execute = args.get("execute", False)
            if (
                set(args) - {"service", "execute"}
                or type(execute) is not bool
                or not isinstance(service, str)
                or service not in SERVICES
            ):
                raise ValueError("Invalid recovery parameters")
            result = self.recover(service, execute)
        else:
            if args:
                raise ValueError("No parameters accepted")
            if name == "robot_wakeup" and self.current["mode"] == "sleeping":
                self.start()
            self.refresh()
            if name == "robot_sleep":
                # Supervisor idle only. Never issue a platform stop or change an executor.
                if (
                    self.context["review_required"]
                    or self.context["unknown"]
                    or any(
                        x in self.health["faults"]
                        for x in ("platform", "base_busy_or_unknown", "watchdog")
                    )
                ):
                    raise ValueError(
                        "Resolve outstanding tasks and confirm controller idle before sleep"
                    )
                self.current["mode"] = "sleeping"
                self.permit.unlink(missing_ok=True)
                self.refresh()
            if name == "robot_self_improve":
                if self.status == "SLEEPING":
                    raise ValueError("Wake the supervisor before planning")
                result = self.propose()
            else:
                result = {
                    "robot_wakeup": dict(health=self.health, context=self.restore(), plan=self.plan),
                    "robot_self_check": self.health,
                    "robot_where_am_i": self.health["location"],
                    "robot_restore_context": self.restore(),
                    "robot_daily_plan": self.plan,
                    "robot_select_next_task": {"task": self.plan["next_task"]},
                    "robot_diagnose": {
                        "findings": [dict(issue=k, check=obs.CHECKS[k]) for k in self.health["faults"]]
                    },
                    "robot_review_experience": self.history,
                    "robot_sleep": {"idle": True, "hardware_stopped_by_supervisor": False},
                }[name]
        return dict(
            session=self.current["session"],
            status=self.status,
            execution_authorized=False,
            result=result,
        )


def respond(app, line):
    try:
        if not line.endswith(b"\n") or len(line) > 4096:
            raise ValueError("Invalid request length")
        msg = json.loads(line)
        if not isinstance(msg, list) or len(msg) != 2:
            raise ValueError("Invalid request")
        result = app.handle(*msg)
        return json.dumps(result, allow_nan=False).encode() + b"\n"
    except (ValueError, RecursionError, UnicodeError) as exc:
        error = str(exc)[:200]
    except (subprocess.SubprocessError, OSError):
        error = "Pi service operation failed or result unknown. Inspect locally."
    return json.dumps(dict(error=error, execution_authorized=False)).encode() + b"\n"


def serve_client(app, conn):
    with conn:
        conn.settimeout(2)
        try:
            with conn.makefile("rb") as stream:
                conn.sendall(respond(app, stream.readline(4097)))
        except OSError:
            logging.warning("Supervisor client disconnected")


def serve():
    folder = directory()
    folder.mkdir(mode=0o700, parents=True, exist_ok=True)
    project = Path(os.environ["ROVER_PROJECT_DIR"]).resolve(strict=True)
    path = folder / "control.sock"
    with lock(folder / "daemon.lock"), socket.socket(socket.AF_UNIX) as sock:
        app = Supervisor(project, folder, Path("/proc/sys/kernel/random/boot_id").read_text().strip())
        path.unlink(missing_ok=True)
        sock.bind(str(path))
        path.chmod(0o600)
        sock.listen(8)
        due = time.monotonic() + 30
        try:
            while True:
                if time.monotonic() >= due:
                    if app.status != "SLEEPING":
                        app.refresh()
                    due = time.monotonic() + 30
                if select.select([sock], [], [], max(0, due - time.monotonic()))[0]:
                    conn, _ = sock.accept()
                    serve_client(app, conn)
        finally:
            path.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["serve", "approve-recovery", *DESCRIPTIONS])
    parser.add_argument("--service", choices=list(SERVICES))
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()
    os.umask(0o077)
    logging.basicConfig(level=logging.INFO)
    if args.action == "serve":
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
        serve()
        return
    if args.action == "approve-recovery":
        if not sys.stdin.isatty() or not args.service:
            parser.error("Use an operator terminal and specify --service")
        print(
            "Verify the base, auxiliary and arm are physically stationary and motion power is isolated."
        )
        if (
            input("Type ISOLATED " + args.service + " to grant one attempt for 45 seconds: ")
            != "ISOLATED " + args.service
        ):
            parser.error("Cancelled")
        reply = request(RECOVERY, {"service": args.service})
        if "error" not in reply:
            save(
                directory() / "permit.json",
                dict(preview=reply["result"]["preview"], timestamp=time.time()),
            )
            print("One local recovery attempt permitted")
            return
    else:
        params = {"service": args.service, "execute": args.execute} if args.action == RECOVERY else {}
        reply = request(args.action, params)
    print(json.dumps(reply, indent=2))
    if "error" in reply:
        sys.exit(1)


if __name__ == "__main__":
    main()
