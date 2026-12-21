"""Authenticated, read-only-to-robot semantic memory service for the MSI.

Run with Python 3.11+ and a CUDA PyTorch installation. The model is loaded only
when starting the server, never when importing the module or on Raspberry Pi.
"""
import argparse
import base64
import binascii
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import hmac
import heapq
import io
import json
import math
import os
from pathlib import Path
import re
import sqlite3
import threading
import time
from contextlib import contextmanager

import numpy as np
from PIL import Image, ImageOps

from robot_memory_client import KINDS, MAX_IMAGE, MAX_REQUEST, text_field

MODEL = "google/embeddinggemma-2"
DIMENSIONS = 768
MAX_PIXELS = 8_000_000
HEX32 = re.compile(r"[0-9a-f]{32}\Z")
HEX64 = re.compile(r"[0-9a-f]{64}\Z")


def normalized(value, dimensions):
    vector = np.asarray(value, dtype=np.float32)
    if vector.shape != (dimensions,) or not np.isfinite(vector).all():
        raise ValueError("invalid embedding dimensions or values")
    norm = float(np.linalg.norm(vector))
    if not math.isfinite(norm) or norm <= 0:
        raise ValueError("invalid embedding norm")
    return (vector / norm).astype("<f4")


def decode_image(encoded):
    if not isinstance(encoded, str) or len(encoded) > ((MAX_IMAGE + 2) // 3) * 4:
        raise ValueError("invalid or oversized image")
    try:
        raw = base64.b64decode(encoded, validate=True)
        if not raw or len(raw) > MAX_IMAGE:
            raise ValueError("image exceeds size limit")
        with Image.open(io.BytesIO(raw)) as image:
            if (image.format not in ("JPEG", "PNG") or image.width * image.height > MAX_PIXELS
                    or image.mode not in ("RGB", "RGBA", "L", "P")):
                raise ValueError("unsupported color JPEG/PNG image")
            image.load()
            rgb = ImageOps.exif_transpose(image).convert("RGB")
            rgb.thumbnail((1280, 1280))
            # Strip metadata (including GPS) and normalize representation.
            stream = io.BytesIO()
            rgb.save(stream, format="JPEG", quality=90)
            return stream.getvalue()
    except (OSError, Image.DecompressionBombError, binascii.Error) as exc:
        raise ValueError("invalid JPEG/PNG image") from exc


class Gemma:
    dimensions = DIMENSIONS
    # Version/revision in the index ID prevents silent mixing of model changes.
    def __init__(self, device="cuda", revision=None):
        from sentence_transformers import SentenceTransformer
        if not revision or not re.fullmatch(r"[0-9a-f]{40}", revision):
            from huggingface_hub import model_info
            revision = model_info(MODEL, revision=revision).sha
        if not revision or not re.fullmatch(r"[0-9a-f]{40}", revision):
            raise ValueError("model revision unresolved; supply --revision with the Hugging Face commit SHA")
        self.model = SentenceTransformer(MODEL, device=device, revision=revision,
                                         config_kwargs={"audio_config": None})
        self.index_id = f"{MODEL}@{revision}:text-vision:v1"
        self.lock = threading.Lock()

    def text(self, value, query=False):
        with self.lock:
            return self.model.encode({"text": value}, prompt_name="SearchQuery" if query else "Document")

    def image(self, jpeg):
        with Image.open(io.BytesIO(jpeg)) as image, self.lock:
            return self.model.encode({"image": image.convert("RGB")})


class Memory:
    def __init__(self, directory, embedder):
        self.root = Path(directory)
        self.root.mkdir(parents=True, exist_ok=True)
        self.db_path = self.root / "memory.sqlite3"
        self.embedder = embedder
        self.dim = embedder.dimensions
        self.lock = threading.RLock()
        with self.connect() as db:
            db.executescript("""
            CREATE TABLE IF NOT EXISTS metadata (key TEXT PRIMARY KEY, value TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS images (
                sha TEXT PRIMARY KEY, jpeg BLOB NOT NULL, vector BLOB NOT NULL);
            CREATE TABLE IF NOT EXISTS memories (
                id INTEGER PRIMARY KEY, entity TEXT NOT NULL, kind TEXT NOT NULL,
                name TEXT NOT NULL, identity TEXT NOT NULL, location TEXT NOT NULL,
                note TEXT NOT NULL, source TEXT NOT NULL, first_seen REAL NOT NULL,
                last_seen REAL NOT NULL, image_sha TEXT REFERENCES images(sha),
                text_vector BLOB NOT NULL);
            CREATE INDEX IF NOT EXISTS entity_time ON memories(entity,last_seen,id);
            CREATE INDEX IF NOT EXISTS kind_location ON memories(kind,location);
            CREATE TABLE IF NOT EXISTS events (
                event_id TEXT PRIMARY KEY, digest TEXT NOT NULL,
                memory_id INTEGER NOT NULL REFERENCES memories(id));
            """)
            for key, value in (("index_id", embedder.index_id), ("dimensions", str(self.dim))):
                db.execute("INSERT OR IGNORE INTO metadata VALUES (?,?)", (key, value))
                if db.execute("SELECT value FROM metadata WHERE key=?", (key,)).fetchone()[0] != value:
                    raise ValueError("database embedding model/dimensions differ; use a new database or reindex")

    @contextmanager
    def connect(self):
        db = sqlite3.connect(self.db_path, timeout=15)
        try:
            db.row_factory = sqlite3.Row
            db.execute("PRAGMA foreign_keys=ON")
            with db:
                yield db
        finally:
            db.close()

    def store(self, body):
        event = body.get("event_id")
        if not isinstance(event, str) or not HEX32.fullmatch(event):
            raise ValueError("event_id must be a lowercase UUID hex string")
        kind = body.get("kind")
        if kind not in KINDS:
            raise ValueError("invalid kind")
        name = text_field(body.get("name"), "name", 100, True)
        identity = text_field(body.get("identity", name), "identity", 100, True)
        location = text_field(body.get("location", ""), "location", 100)
        note = text_field(body.get("note", ""), "note", 2000)
        source = text_field(body.get("source", "operator_or_agent_report"), "source", 100, True)
        stamp = body.get("observed_at")
        if type(stamp) not in (int, float) or not math.isfinite(stamp) or not 0 < stamp <= time.time() + 300:
            raise ValueError("invalid observation timestamp; synchronize device clocks")
        digest = hashlib.sha256(json.dumps(body, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()
        entity = hashlib.sha256((kind + "\0" + identity.casefold()).encode()).hexdigest()
        image = body.get("image_b64")
        with self.lock, self.connect() as db:
            old = db.execute("SELECT digest,memory_id FROM events WHERE event_id=?", (event,)).fetchone()
            if old:
                if old["digest"] != digest:
                    raise ValueError("conflicting event id")
                return {"status": "replayed", "event_id": event, "memory_id": old["memory_id"]}
            jpeg = decode_image(image) if image is not None else None
            sha = hashlib.sha256(jpeg).hexdigest() if jpeg is not None else None
            current = db.execute("SELECT * FROM memories WHERE entity=? ORDER BY last_seen DESC,id DESC LIMIT 1",
                                 (entity,)).fetchone()
            # Only merge identical observations within the same explicitly named identity.
            # Similar-looking items/places are never auto-merged. An older, out-of-order
            # observation cannot overwrite a more recent location.
            same = current and all(current[k] == v for k, v in (
                ("name", name), ("location", location), ("note", note), ("source", source), ("image_sha", sha)))
            if same and stamp >= current["last_seen"]:
                memory_id = current["id"]
                db.execute("UPDATE memories SET last_seen=? WHERE id=?", (stamp, memory_id))
                status = "duplicate"
            else:
                if sha and not db.execute("SELECT 1 FROM images WHERE sha=?", (sha,)).fetchone():
                    vector = normalized(self.embedder.image(jpeg), self.dim).tobytes()
                    db.execute("INSERT INTO images VALUES (?,?,?)", (sha, jpeg, vector))
                description = f"{kind}: {name}. Location: {location}. Observation: {note}"
                vector = normalized(self.embedder.text(description), self.dim).tobytes()
                memory_id = db.execute("""INSERT INTO memories
                    (entity,kind,name,identity,location,note,source,first_seen,last_seen,image_sha,text_vector)
                    VALUES (?,?,?,?,?,?,?,?,?,?,?)""",
                    (entity,kind,name,identity,location,note,source,stamp,stamp,sha,vector)).lastrowid
                status = "stored"
            db.execute("INSERT INTO events VALUES (?,?,?)", (event, digest, memory_id))
        return {"status": status, "event_id": event, "memory_id": memory_id}

    def search(self, body):
        query = text_field(body.get("query", ""), "query", 1000)
        image = body.get("image_b64")
        if bool(query) == (image is not None):
            raise ValueError("provide exactly one text query or image")
        kind = body.get("kind")
        if kind is not None and kind not in (*KINDS, "place"):
            raise ValueError("invalid kind")
        location = text_field(body.get("location", ""), "location", 100)
        limit = body.get("limit", 5)
        if type(limit) is not int or not 1 <= limit <= 20:
            raise ValueError("limit must be 1-20")
        history = body.get("include_history", False)
        if type(history) is not bool:
            raise ValueError("include_history must be boolean")
        with self.lock:
            vector = normalized(self.embedder.image(decode_image(image)) if image is not None
                                else self.embedder.text(query, query=True), self.dim)
        clauses, params = [], []
        if not history:
            clauses.append("""NOT EXISTS (SELECT 1 FROM memories n WHERE n.entity=m.entity
                AND (n.last_seen>m.last_seen OR (n.last_seen=m.last_seen AND n.id>m.id)))""")
        if kind == "place":
            clauses.append("m.kind IN ('location','landmark')")
        elif kind:
            clauses.append("m.kind=?"); params.append(kind)
        if location:
            clauses.append("m.location=? COLLATE NOCASE"); params.append(location)
        sql = "SELECT m.*,i.vector AS image_vector FROM memories m LEFT JOIN images i ON i.sha=m.image_sha"
        if clauses:
            sql += " WHERE " + " AND ".join(clauses)
        candidates = []
        with self.connect() as db:
            for row in db.execute(sql, params):
                scores = {}
                if image is None:
                    scores["text"] = float(np.dot(vector, np.frombuffer(row["text_vector"], dtype="<f4")))
                if row["image_vector"] is not None:
                    scores["image"] = float(np.dot(vector, np.frombuffer(row["image_vector"], dtype="<f4")))
                if not scores:
                    continue
                score = max(scores.values())
                candidate = {"memory_id": row["id"], "kind": row["kind"], "name": row["name"],
                    "identity": row["identity"], "location": row["location"], "note": row["note"],
                    "observed_at": row["last_seen"], "first_seen": row["first_seen"], "source": row["source"],
                    "image_sha": row["image_sha"], "similarity": round(max(-1., min(1., score)), 6),
                    "matched_by": max(scores, key=scores.get), "verified_current": False}
                rank = (candidate["similarity"], candidate["observed_at"], candidate["memory_id"])
                if len(candidates) < limit:
                    heapq.heappush(candidates, (rank, candidate))
                elif rank > candidates[0][0]:
                    heapq.heapreplace(candidates, (rank, candidate))
        return {"candidates": [item[1] for item in sorted(candidates, reverse=True)], "model": self.embedder.index_id,
                "execution_allowed": False, "note": "Similarity is not confidence, verified identity, pose or authorization. Re-observe before using a memory."}

    def stats(self):
        with self.connect() as db:
            memories = db.execute("SELECT COUNT(*) FROM memories").fetchone()[0]
            images, image_bytes = db.execute("SELECT COUNT(*), COALESCE(SUM(LENGTH(jpeg)),0) FROM images").fetchone()
            events = db.execute("SELECT COUNT(*) FROM events").fetchone()[0]
        return {"model": self.embedder.index_id, "dimensions": self.dim, "memories": memories,
                "unique_images": images, "image_bytes": image_bytes, "acknowledged_events": events,
                "database_bytes": self.db_path.stat().st_size}

    def get_image(self, sha):
        if not HEX64.fullmatch(sha):
            return None
        with self.connect() as db:
            row = db.execute("SELECT jpeg FROM images WHERE sha=?", (sha,)).fetchone()
        return row[0] if row else None


def make_server(address, token, memory):
    if not isinstance(token, str) or len(token) < 24:
        raise ValueError("ROBOT_MEMORY_TOKEN must be at least 24 characters")

    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(30)

        def log_message(self, fmt, *args):
            # Do not record request bodies, image contents or authorization.
            pass

        def reply(self, code, data, content_type="application/json"):
            payload = json.dumps(data, allow_nan=False).encode() if content_type == "application/json" else data
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(payload)

        def authorized(self):
            supplied = self.headers.get("Authorization", "")
            if not hmac.compare_digest(supplied.encode(), ("Bearer " + token).encode()):
                self.reply(401, {"error": "unauthorized"})
                return False
            return True

        def do_GET(self):
            if not self.authorized():
                return
            if self.path in ("/health", "/v1/stats"):
                self.reply(200, memory.stats())
            elif self.path.startswith("/v1/images/"):
                jpeg = memory.get_image(self.path.removeprefix("/v1/images/"))
                if jpeg is None:
                    self.reply(404, {"error": "not found"})
                else:
                    self.reply(200, jpeg, "image/jpeg")
            else:
                self.reply(404, {"error": "not found"})

        def do_POST(self):
            if not self.authorized():
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= MAX_REQUEST:
                    raise ValueError("invalid request size")
                if self.headers.get("Content-Type", "").split(";")[0] != "application/json":
                    raise ValueError("JSON body required")
                body = json.loads(self.rfile.read(size))
                if not isinstance(body, dict):
                    raise ValueError("JSON object required")
                if self.path == "/v1/store":
                    self.reply(200, memory.store(body))
                elif self.path == "/v1/search":
                    self.reply(200, memory.search(body))
                else:
                    self.reply(404, {"error": "not found"})
            except (ValueError, TypeError, UnicodeError) as exc:
                self.reply(400, {"error": str(exc)[:200]})
            except Exception:
                self.reply(503, {"error": "memory processing unavailable"})

    return ThreadingHTTPServer(address, Handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8095)
    parser.add_argument("--data-dir", default=str(Path.home() / "RobotMemory"))
    parser.add_argument("--device", default="cuda")
    parser.add_argument("--revision", default=None, help="pin a Hugging Face commit for a stable embedding index")
    args = parser.parse_args()
    token = os.environ.get("ROBOT_MEMORY_TOKEN", "")
    if len(token) < 24:
        parser.error("set ROBOT_MEMORY_TOKEN (at least 24 characters)")
    embedder = Gemma(args.device, args.revision)
    with make_server((args.bind, args.port), token, Memory(args.data_dir, embedder)) as server:
        print(f"Memory listening on {args.bind}:{args.port}, index={embedder.index_id}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
