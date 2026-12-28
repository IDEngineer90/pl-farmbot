"""Read-only Pi diagnostics and explicitly configured local specialist calls.

Never opens robot devices, uses a shell, accepts an arbitrary command/URL,
modifies services, or executes a movement. Peer access is not an OS sandbox.
"""
from datetime import datetime, timezone
from contextlib import closing
from pathlib import Path
import http.client
import json
import os
import stat
import subprocess
import time

TOOLSET = "pi_diagnostics"
GROUPS = ("host", "versions", "devices", "ports", "services", "repo", "mapping")
PEERS = ("vision-evidence", "mapping-evidence", "memory-evidence")
MAX_CHARS = 1800
PEER_MAX = 65536

def stamp():
    return datetime.now(timezone.utc).isoformat()

def bounded(value, limit=MAX_CHARS):
    value = str(value)
    return value if len(value) <= limit else value[:limit] + "\n[truncated]"

def command(argv):
    """Only called with static argv below; never with model-supplied strings."""
    try:
        env = dict(os.environ, GIT_OPTIONAL_LOCKS="0", LC_ALL="C")
        p = subprocess.run(argv, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE, text=True, errors="replace",
                           timeout=6, shell=False, env=env)
        return {"command": argv, "exit": p.returncode,
                "stdout": bounded(p.stdout), "stderr": bounded(p.stderr, 600)}
    except FileNotFoundError:
        return {"command": argv, "error": "not installed/on PATH"}
    except subprocess.TimeoutExpired:
        return {"command": argv, "error": "timeout"}
    except OSError as exc:
        return {"command": argv, "error": bounded(exc, 300)}

def project():
    return Path(os.environ.get("ROVER_PROJECT_DIR", "")).expanduser().resolve()

def read_json_summary(path, keys):
    try:
        with path.open("rb") as f:
            data = f.read(262145)
        if len(data) > 262144:
            return {"error": "snapshot too large", "file": str(path)}
        row = json.loads(data)
        if not isinstance(row, dict):
            raise ValueError("not an object")
        # Only scalar evidence, never raw maps, history, images or configuration secrets.
        observed = {k: bounded(row[k], 160) if isinstance(row[k], str) else row[k]
                    for k in keys if k in row and
                    (row[k] is None or isinstance(row[k], (int, float, bool, str)))}
        ts = row.get("timestamp")
        age = time.time()-ts if type(ts) in (int, float) else None
        return {"file": str(path), "age_s": round(age, 2) if age is not None and 0 <= age < 1e12 else None,
                "evidence": observed, "verified_by_probe": False}
    except (OSError, ValueError, TypeError, RecursionError):
        return {"file": str(path), "error": "snapshot unavailable/invalid"}

def probe(args):
    group = args.get("group")
    if group not in GROUPS or set(args) != {"group"}:
        return {"error": "choose exactly one supported group"}
    start = stamp()
    if group == "repo" and not os.environ.get("ROVER_PROJECT_DIR"):
        return {"error": "ROVER_PROJECT_DIR not configured"}
    root = project()
    commands = {
        "host": [["uname", "-srmo"], ["free", "-h"], ["df", "-h", str(root)],
                 ["uptime"], ["vcgencmd", "measure_temp"]],
        "versions": [["python3", "--version"], ["hermes", "--version"],
                     ["dpkg-query", "-W", "-f=${Package} ${Version}\\n",
                      "rtabmap*", "librealsense*", "libopencv*"],
                     ["pkg-config", "--modversion", "rtabmap_core"]],
        "devices": [["lsusb"], ["ls", "-l", "/dev/serial/by-id"],
                    ["ls", "-l", "/dev/serial/by-path"]],
        "ports": [["ss", "-lnt"], ["ss", "-lnu"]],
        "services": [["systemctl", "--failed", "--no-pager", "--plain"],
                     ["systemctl", "--user", "--failed", "--no-pager", "--plain"],
                     ["systemctl", "--user", "list-units", "--type=service",
                      "--state=running", "--no-pager", "--plain"],
                     ["systemctl", "list-units", "--type=service", "--state=running",
                      "--no-pager", "--plain"]],
        "repo": [["git", "-C", str(root), "branch", "--show-current"],
                 ["git", "-C", str(root), "log", "-1", "--format=%h %s"],
                 ["git", "-C", str(root), "status", "--short"]],
    }
    result = {"group": group, "observed_at": start, "commands": []}
    if group == "mapping":
        if not os.environ.get("ROVER_PROJECT_DIR"):
            return {"error": "ROVER_PROJECT_DIR not configured"}
        runtime = Path(os.environ.get("ROVER_RUNTIME_DIR") or root / ".robot_runtime")
        result["snapshots"] = [
            read_json_summary(runtime / "mapping_status.json", ("timestamp", "mode", "map_id",
                "native_session", "tracking", "verified", "localization_valid", "reason", "closed")),
            read_json_summary(runtime / "localization.json", ("timestamp", "source", "map_id",
                "x_m", "y_m", "yaw_deg", "position_error_m", "verified", "tracking_ok")),
        ]
        worker = root / "build/mapping/pl_rgbd_worker"
        result["worker_present"] = worker.is_file()
        return result
    result["commands"] = [command(argv) for argv in commands[group]]
    return result

def peer_file():
    # Operator-managed, outside the repository: never expose its contents.
    return Path.home() / ".config/pl-farmbot/systems-engineer-peers.json"

def peer_config():
    try:
        path = peer_file()
        if path.is_symlink() or not stat.S_ISREG(path.stat().st_mode) or path.stat().st_mode & 0o077:
            return {}, "peer file must be a private regular file (chmod 600)"
        with path.open("rb") as f:
            raw = f.read(16385)
        if len(raw) > 16384:
            return {}, "peer file too large"
        data = json.loads(raw)
        if not isinstance(data, dict):
            raise ValueError()
        valid = {}
        for name in PEERS:
            item = data.get(name)
            if item is None:
                continue
            if (not isinstance(item, dict) or set(item) != {"port", "model", "key"}
                or type(item["port"]) is not int or not 1024 <= item["port"] <= 65535
                or not isinstance(item["model"], str) or not 1 <= len(item["model"]) <= 128
                or not isinstance(item["key"], str) or not 1 <= len(item["key"]) <= 512
                or any(ord(c) < 32 or ord(c) > 126 for c in item["key"])):
                return {}, "invalid peer entry; check operator configuration"
            valid[name] = item
        return valid, None
    except FileNotFoundError:
        return {}, "no peers configured; use Paperclip handoff"
    except (OSError, ValueError, TypeError, RecursionError):
        return {}, "invalid or unreadable peer configuration"

def discover(args):
    if args:
        return {"error": "no arguments expected"}
    config, error = peer_config()
    return {"configured": list(config), "supported": list(PEERS),
            "note": error or "Configured only; reachability and tool scope require operator verification. Paperclip for long/motion tasks."}

def call_peer(args):
    if set(args) != {"agent", "request"}:
        return {"error": "agent and request required"}
    name, request = args["agent"], args["request"]
    if name not in PEERS or not isinstance(request, str) or not 1 <= len(request) <= 1200:
        return {"error": "unknown specialist or request exceeds 1200 characters"}
    config, error = peer_config()
    if error or name not in config:
        return {"error": error or "specialist not configured", "handoff": "Paperclip"}
    peer = config[name]
    payload = json.dumps({"model": peer["model"], "stream": False,
         "messages": [{"role": "user", "content":
             "Read-only evidence request. No motion, hardware ownership changes, file edits, "
             "service changes or nested delegation. Use only your evidence tools. "
             "Return a compact JSON summary with timestamp, evidence, uncertainty and blockers.\n" + request}]})
    # Localhost only, no redirects/proxies, no user-supplied URL, no secret in output.
    try:
        with closing(http.client.HTTPConnection("127.0.0.1", peer["port"], timeout=60)) as conn:
            conn.request("POST", "/v1/chat/completions", payload,
                         {"Content-Type": "application/json", "Authorization": "Bearer " + peer["key"]})
            reply = conn.getresponse()
            if reply.status != 200:
                return {"agent": name, "error": "gateway HTTP " + str(reply.status)}
            raw = reply.read(PEER_MAX+1)
            if len(raw) > PEER_MAX:
                return {"agent": name, "error": "response exceeded limit"}
        data = json.loads(raw)
        msg = data["choices"][0]["message"]["content"]
        if not isinstance(msg, str):
            raise ValueError("missing text")
        return {"agent": name, "received_at": stamp(), "reported_evidence": bounded(msg.replace(peer["key"], "[redacted]"), 2400),
                "independently_verified": False}
    except (OSError, http.client.HTTPException, ValueError, KeyError, IndexError, TypeError, RecursionError):
        # Timeout does not guarantee the remote task stopped. Never retry automatically.
        return {"agent": name, "error": "gateway failure/timeout; remote outcome unknown",
                "handoff": "check specialist run before retrying"}

def register(ctx):
    def add(name, desc, props, required, fn):
        def handler(args, **kw):
            if not isinstance(args, dict):
                return json.dumps({"error": "expected object"})
            result = fn(args)
            return json.dumps(result, default=str)
        ctx.register_tool(name=name, toolset=TOOLSET, handler=handler,
            schema={"name": name, "description": desc, "parameters": {
                "type": "object", "properties": props, "required": required, "additionalProperties": False}})
    add("pi_probe", "Read fixed Pi diagnostics; no shell or motion.", {"group": {
        "type": "string", "enum": list(GROUPS)}}, ["group"], probe)
    add("agent_discover", "List configured read-only local specialist agents.", {}, [], discover)
    add("agent_call", "Ask a configured local evidence agent; return brief reported evidence.", {
        "agent": {"type": "string", "enum": list(PEERS)},
        "request": {"type": "string", "maxLength": 1200}}, ["agent", "request"], call_peer)
