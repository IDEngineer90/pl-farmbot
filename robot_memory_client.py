"""Pi-side durable observation outbox and authenticated MSI memory client.

Standard-library only. Never acquires a camera, calls a motor, or downloads a
model. Queue writes are local; network delivery happens separately.
"""
import argparse
import base64
import json
import os
from pathlib import Path
import sqlite3
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from contextlib import contextmanager

MAX_IMAGE = 4 * 1024 * 1024
MAX_REQUEST = 6 * 1024 * 1024
KINDS = ("object", "location", "landmark", "experience", "failure")
MAX_QUEUE_BYTES = 256 * 1024 * 1024
MAX_QUEUE_ROWS = 5000


def enabled():
    return bool(os.environ.get("ROBOT_MEMORY_URL"))


def text_field(value, field, maximum, required=False):
    if not isinstance(value, str) or len(value) > maximum:
        raise ValueError(f"{field} must be text of at most {maximum} characters")
    value = value.strip()
    if required and not value:
        raise ValueError(f"{field} is required")
    return value


def image_payload(path):
    with open(path, "rb") as f:
        data = f.read(MAX_IMAGE + 1)
    if not data or len(data) > MAX_IMAGE:
        raise ValueError("image must be 1 byte to 4 MiB")
    if not (data.startswith(b"\xff\xd8\xff") or data.startswith(b"\x89PNG\r\n\x1a\n")):
        raise ValueError("only JPEG or PNG color images are supported")
    return base64.b64encode(data).decode("ascii")


def observation(kind, name, location="", note="", image=None, observed_at=None,
                identity=None, event_id=None, source="operator_or_agent_report"):
    if kind not in KINDS:
        raise ValueError("unsupported memory kind")
    name = text_field(name, "name", 100, True)
    identity = text_field(identity if identity is not None else name, "identity", 100, True)
    location = text_field(location, "location", 100)
    note = text_field(note, "note", 2000)
    return {"event_id": event_id or uuid.uuid4().hex,
            "kind": kind, "name": name, "identity": identity, "location": location,
            "note": note, "observed_at": time.time() if observed_at is None else observed_at,
            "source": text_field(source, "source", 100, True), "image_b64": image}


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


class Client:
    def __init__(self, url, token, timeout=15):
        parsed = urllib.parse.urlsplit(url)
        if (parsed.scheme not in ("http", "https") or not parsed.hostname or
                parsed.username or parsed.password or parsed.query or parsed.fragment
                or parsed.path not in ("", "/")):
            raise ValueError("ROBOT_MEMORY_URL must be an http(s) origin without credentials/path")
        if not token or len(token) < 24:
            raise ValueError("ROBOT_MEMORY_TOKEN must be at least 24 characters")
        self.url, self.token, self.timeout = url.rstrip("/"), token, timeout
        # Never forward camera observations or bearer token to a redirect or proxy.
        self.opener = urllib.request.build_opener(NoRedirect(), urllib.request.ProxyHandler({}))

    @classmethod
    def from_env(cls):
        return cls(os.environ.get("ROBOT_MEMORY_URL", ""), os.environ.get("ROBOT_MEMORY_TOKEN", ""))

    def request(self, route, body=None):
        data = json.dumps(body, allow_nan=False).encode() if body is not None else None
        if data and len(data) > MAX_REQUEST:
            raise ValueError("memory request is too large")
        req = urllib.request.Request(self.url + route, data=data,
            headers={"Content-Type": "application/json", "Authorization": "Bearer " + self.token})
        with self.opener.open(req, timeout=self.timeout) as response:
            raw = response.read(MAX_REQUEST + 1)
        if len(raw) > MAX_REQUEST:
            raise ValueError("memory response too large")
        answer = json.loads(raw)
        if not isinstance(answer, dict) or answer.get("error"):
            raise ValueError("memory service returned an invalid response")
        return answer

    def store(self, record):
        response = self.request("/v2/store" if "details" in record else "/v1/store", record)
        if response.get("event_id") != record["event_id"] or response.get("status") not in (
                "stored", "duplicate", "replayed"):
            raise ValueError("memory service did not acknowledge the exact event")
        return response

    def search(self, **query):
        return self.request("/v2/search" if "map_id" in query or "solutions_only" in query else "/v1/search", query)

    def stats(self):
        return self.request("/v1/stats")


class Outbox:
    def __init__(self, root):
        self.path = Path(root) / "semantic_memory_outbox.sqlite3"

    @contextmanager
    def connect(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        db = sqlite3.connect(self.path, timeout=5)
        try:
            db.execute("CREATE TABLE IF NOT EXISTS pending (event_id TEXT PRIMARY KEY, payload BLOB NOT NULL, created REAL NOT NULL)")
            db.execute("CREATE TABLE IF NOT EXISTS rejected (event_id TEXT PRIMARY KEY, payload BLOB NOT NULL, reason TEXT NOT NULL, created REAL NOT NULL)")
            with db:
                yield db
        finally:
            db.close()

    def enqueue(self, record):
        payload = json.dumps(record, allow_nan=False, separators=(",", ":")).encode("utf-8")
        if len(payload) > MAX_REQUEST:
            raise ValueError("observation too large")
        with self.connect() as db:
            db.execute("BEGIN IMMEDIATE")
            old = db.execute("SELECT payload FROM pending WHERE event_id=?", (record["event_id"],)).fetchone()
            if db.execute("SELECT 1 FROM rejected WHERE event_id=?", (record["event_id"],)).fetchone():
                raise ValueError("event is quarantined; operator review required")
            if old is not None:
                if old[0] != payload:
                    raise ValueError("conflicting queued event id")
                return {"status": "queued", "event_id": record["event_id"]}
            count, used = db.execute("SELECT COUNT(*), COALESCE(SUM(LENGTH(payload)),0) FROM (SELECT payload FROM pending UNION ALL SELECT payload FROM rejected)").fetchone()
            if count >= MAX_QUEUE_ROWS or used + len(payload) > MAX_QUEUE_BYTES:
                raise ValueError("local memory outbox full; sync it before adding observations")
            db.execute("INSERT INTO pending VALUES (?,?,?)", (record["event_id"], payload, time.time()))
        return {"status": "queued", "event_id": record["event_id"]}

    def stats(self):
        with self.connect() as db:
            count, used = db.execute("SELECT COUNT(*), COALESCE(SUM(LENGTH(payload)),0) FROM pending").fetchone()
            rejected, rejected_bytes = db.execute("SELECT COUNT(*), COALESCE(SUM(LENGTH(payload)),0) FROM rejected").fetchone()
        return {"pending": count, "pending_payload_bytes": used, "rejected": rejected, "rejected_payload_bytes": rejected_bytes}

    def sync(self, client, limit=10):
        if type(limit) is not int or not 1 <= limit <= 100:
            raise ValueError("limit must be 1-100")
        with self.connect() as db:
            rows = db.execute("SELECT event_id FROM pending ORDER BY created,event_id LIMIT ?", (limit,)).fetchall()
        sent, error = 0, None
        for (event_id,) in rows:
            with self.connect() as db:
                row = db.execute("SELECT payload FROM pending WHERE event_id=?", (event_id,)).fetchone()
            if row is None:
                continue
            try:
                client.store(json.loads(row[0]))
            except urllib.error.HTTPError as exc:
                exc.close()
                if exc.code != 400:
                    error = f"HTTP {exc.code}"
                    break
                # A permanent validation failure (not an outage) is quarantined,
                # preserving its exact payload for operator inspection/recovery.
                with self.connect() as db:
                    db.execute("INSERT OR IGNORE INTO rejected SELECT event_id,payload,?,created FROM pending WHERE event_id=?",
                               ("server rejected event (HTTP 400)", event_id))
                    db.execute("DELETE FROM pending WHERE event_id=?", (event_id,))
                error = "one or more events rejected; inspect outbox"
                continue
            except Exception as exc:
                # Never delete an unacknowledged event, even after network timeout.
                # Avoid echoing server response bodies/token into tool output.
                error = type(exc).__name__
                break
            with self.connect() as db:
                sent += db.execute("DELETE FROM pending WHERE event_id=?", (event_id,)).rowcount
        return {"sent": sent, **self.stats(), "error": error}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime-dir", default=os.environ.get("ROBOT_MEMORY_OUTBOX") or os.environ.get("ROVER_RUNTIME_DIR") or
                        str(Path(os.environ.get("ROVER_PROJECT_DIR", ".")) / ".robot_runtime"))
    parser.add_argument("--watch", action="store_true", help="retry queued meaningful events every 15 seconds")
    args = parser.parse_args()
    client = Client.from_env()
    outbox = Outbox(args.runtime_dir)
    while True:
        print(json.dumps(outbox.sync(client)), flush=True)
        if not args.watch:
            break
        time.sleep(15)


if __name__ == "__main__":
    main()
