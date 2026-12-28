"""Local persistent coordination and reviewed-path records (Raspberry Pi/Linux).

The files are cooperative controller state, not an authorization boundary
against programs/users with the same filesystem privileges.
"""
import contextlib
import hashlib
import json
import os
from pathlib import Path
import re
import secrets
import tempfile
import time
try:
    import fcntl
except ImportError:
    fcntl = None

ROOT = Path(os.environ.get("ROVER_RUNTIME_DIR") or
            (Path(os.environ.get("ROVER_PROJECT_DIR", ".")) / ".robot_runtime"))
NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}\Z")
PLAN_ID = re.compile(r"[0-9a-f]{32}\Z")
PLAN_TTL_S = 300


class Busy(ValueError):
    pass


def name(value):
    if not isinstance(value, str) or not NAME.fullmatch(value):
        raise ValueError("name must contain 1-64 letters, digits, underscores or hyphens")
    return value


def read(path, default=None):
    try:
        with path.open(encoding="utf-8") as f:
            return json.load(f)
    except FileNotFoundError:
        return default


def write(path, record):
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    fd, temp = tempfile.mkstemp(dir=path.parent, prefix=".tmp-")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(record, f, allow_nan=False, sort_keys=True)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temp, path)
    finally:
        if os.path.exists(temp):
            os.unlink(temp)


@contextlib.contextmanager
def action_lock():
    """One mutating tool transaction across processes sharing ROOT."""
    if fcntl is None:
        raise ValueError("shared control requires Linux file locking")
    ROOT.mkdir(mode=0o700, parents=True, exist_ok=True)
    with (ROOT / "action.lock").open("a") as f:
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as e:
            raise Busy("another robot action is active; do not queue or retry automatically") from e
        try:
            yield
        finally:
            fcntl.flock(f, fcntl.LOCK_UN)


def lease():
    value = read(ROOT / "control.json")
    if value is not None and (not isinstance(value, dict) or
                              not isinstance(value.get("token"), str) or
                              not isinstance(value.get("owner"), str)):
        raise ValueError("malformed control lease; operator inspection required")
    return value


def public_lease():
    value = lease()
    return {"active": bool(value), "owner": value["owner"] if value else None,
            "acquired_at": value.get("acquired_at") if value else None,
            "required": os.environ.get("ROVER_REQUIRE_CONTROL_LEASE") == "1"}


def authorize(token):
    value = lease()
    if value is None:
        if token is not None or os.environ.get("ROVER_REQUIRE_CONTROL_LEASE") == "1":
            raise PermissionError("CONTROL_LEASE_REQUIRED")
    elif not isinstance(token, str) or not secrets.compare_digest(value["token"], token):
        raise PermissionError("CONTROL_OWNED_BY_ANOTHER_AGENT")


def acquire(owner):
    owner = name(owner)
    if lease() is not None:
        raise PermissionError("CONTROL_ALREADY_OWNED")
    value = {"owner": owner, "token": secrets.token_urlsafe(32), "acquired_at": time.time()}
    write(ROOT / "control.json", value)
    return {"success": True, "owner": owner, "control_token": value["token"],
            "note": "Explicit release required; no automatic expiry or takeover."}


def release(token):
    if lease() is None:
        raise PermissionError("NO_CONTROL_LEASE")
    authorize(token)
    (ROOT / "control.json").unlink()


def saved_path(value):
    return ROOT / "positions" / (name(value) + ".json")


def saved_names():
    folder = ROOT / "positions"
    return sorted(p.stem for p in folder.glob("*.json") if NAME.fullmatch(p.stem))


def digest(record):
    return hashlib.sha256(json.dumps(record, sort_keys=True, separators=(",", ":"),
                                     allow_nan=False).encode()).hexdigest()


def make_plan(record):
    plan = {**record, "plan_id": secrets.token_hex(16), "created_at": time.time()}
    plan["plan_sha256"] = digest(plan)
    write(ROOT / "plans" / (plan["plan_id"] + ".json"), plan)
    return plan


def plan_path(plan_id, folder):
    if not isinstance(plan_id, str) or not PLAN_ID.fullmatch(plan_id):
        raise ValueError("invalid plan_id")
    return ROOT / folder / (plan_id + ".json")


def load_plan(plan_id):
    plan = read(plan_path(plan_id, "plans"))
    if not isinstance(plan, dict) or plan.get("plan_id") != plan_id:
        raise ValueError("unknown or consumed plan")
    expected = digest({k: v for k, v in plan.items() if k != "plan_sha256"})
    if plan.get("plan_sha256") != expected:
        raise ValueError("plan integrity mismatch")
    age = time.time() - plan["created_at"]
    if not 0 <= age <= PLAN_TTL_S:
        raise ValueError("plan expired; create a new preview")
    return plan


def consume_approved_plan(plan):
    """Only independently validated paths can be dispatched. No Hermes tool
    creates approvals. The local trusted validator must match exact plan hash.
    A human operator still has to authorize the physical movement.
    """
    path = plan_path(plan["plan_id"], "approvals")
    approval = read(path)
    if (not isinstance(approval, dict) or approval.get("plan_sha256") != plan["plan_sha256"]
            or approval.get("path_validated") is not True
            or not isinstance(approval.get("validator"), str) or not approval["validator"].strip()):
        raise PermissionError("PATH_APPROVAL_REQUIRED: no independently validated path for this exact plan")
    # Consume BEFORE dispatch, including on communication failure. Never retry.
    path.unlink()
    plan_path(plan["plan_id"], "plans").unlink()
