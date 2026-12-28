"""Authenticated, read-only-to-robot semantic memory service for the MSI.

Run with Python 3.11+ and a CUDA PyTorch installation. The model is loaded only
when embedding or searching on the MSI. The Pi runs the lightweight client.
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
from memory_storage import Storage, db_path, revision_at

from memory_fields import details, validate, GPS, fields, LABEL, XY, LIMIT, NUMBER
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


def decode_image(encoded, original=False):
    if not isinstance(encoded, str) or len(encoded) > ((MAX_IMAGE + 2) // 3) * 4:
        raise ValueError("invalid or oversized image")
    try:
        raw = base64.b64decode(encoded, validate=True)
        if not raw or len(raw) > MAX_IMAGE:
            raise ValueError("image exceeds size limit")
        with Image.open(io.BytesIO(raw)) as image:
            if (
                image.format not in ("JPEG", "PNG")
                or image.width * image.height > MAX_PIXELS
                or image.mode not in ("RGB", "RGBA", "L", "P")
            ):
                raise ValueError("unsupported color JPEG/PNG image")
            image.load()
            if original:
                return raw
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
        if not revision or not re.fullmatch(r"[0-9a-f]{40}", revision):
            from huggingface_hub import model_info

            revision = model_info(MODEL, revision=revision).sha
        if not revision or not re.fullmatch(r"[0-9a-f]{40}", revision):
            raise ValueError(
                "model revision unresolved; supply --revision with the Hugging Face commit SHA"
            )
        self.device, self.revision = device, revision
        self.model = None
        self.index_id = f"{MODEL}@{revision}:text-vision:v1"
        self.lock = threading.Lock()

    def load(self):
        # Defer GPU/model startup so reporting and exact lookups survive model outages.
        if self.model is not None:
            return self.model
        import torch
        from sentence_transformers import SentenceTransformer

        device, revision = self.device, self.revision
        dtype = (
            torch.bfloat16
            if device.startswith("cuda") and torch.cuda.is_bf16_supported()
            else torch.float32
        )
        self.model = SentenceTransformer(
            MODEL,
            device=device,
            revision=revision,
            model_kwargs={"torch_dtype": dtype},
            config_kwargs={"audio_config": None},
        )
        return self.model

    def text(self, value, query=False):
        with self.lock:
            return self.load().encode(
                {"text": value}, prompt_name="SearchQuery" if query else "Document"
            )

    def image(self, jpeg):
        with Image.open(io.BytesIO(jpeg)) as image, self.lock:
            return self.load().encode({"image": image.convert("RGB")})


SELECT = """SELECT m.*,{extra}r.evidence AS review_evidence,r.reviewed_at,
            (SELECT json_object('observation_id',p.id,'location',p.location,
              'observed_at',p.first_seen,'verified_at',p.verified_at,'map_id',p.map_id,
              'position_m',json_extract(p.details,'$.position_m'),'gps',json_extract(p.details,'$.gps'))
              FROM memories p WHERE p.object_id=m.object_id AND p.verified_at IS NOT NULL
              ORDER BY p.first_seen DESC,p.id DESC LIMIT 1) AS verified_location
            FROM memories m
            LEFT JOIN lessons r ON r.memory_id=m.id"""
LATEST = """NOT EXISTS (SELECT 1 FROM memories n WHERE n.entity=m.entity
            AND (n.last_seen>m.last_seen OR (n.last_seen=m.last_seen AND n.id>m.id)))"""


def public(row):
    result = {
        key: row[key]
        for key in (
            "kind",
            "name",
            "identity",
            "location",
            "note",
            "source",
            "first_seen",
            "image_sha",
        )
    }
    result.update(json.loads(row["details"]))
    result["description"] = row["note"]
    result.update(
        observation_id=row["id"],
        object_id=row["object_id"],
        image_id=row["image_id"],
        image_path=row["image_path"],
        embedding_state=row["state"],
        location_verified_at=row["verified_at"],
        last_verified_location=(
            json.loads(row["verified_location"]) if row["verified_location"] else None
        ),
    )
    result.update(memory_id=row["id"], observed_at=row["last_seen"], verified_current=False)
    if row["reviewed_at"] is not None:
        result.update(
            reviewed_at=row["reviewed_at"],
            review_evidence=row["review_evidence"],
            solution_verified=True,
        )
    return result


def distance(a, b):
    lat1, lat2 = map(math.radians, (a["latitude"], b["latitude"]))
    lon = math.radians(a["longitude"] - b["longitude"])
    d = math.sin((lat1 - lat2) / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(lon / 2) ** 2
    return 12742000 * math.asin(math.sqrt(min(1, max(0, d))))


class Memory(Storage):
    def encode(self, row, cached):
        description = (
            f"{row['kind']}: {row['name']}. Location: {row['location']}. Observation: {row['note']}"
        )
        data = json.loads(row["details"])
        for key in ("outcome", "problem", "solution", "evidence"):
            if key in data:
                description += f" {key}: {data[key]}"
        vectors = {"text": normalized(self.embedder.text(description), self.dim).tobytes()}
        if row["image_id"]:
            raw = self.image_bytes(row["image_path"], row["image_sha"])
            jpeg = decode_image(base64.b64encode(raw).decode())
            vectors["image"] = (
                cached[0] if cached else normalized(self.embedder.image(jpeg), self.dim).tobytes()
            )
        return vectors

    def receipt(self, mid, event, status):
        with self.connect() as db:
            row = db.execute(
                "SELECT object_id,image_id,state FROM observations WHERE id=?", (mid,)
            ).fetchone()
        return dict(
            status=status,
            event_id=event,
            memory_id=mid,
            observation_id=mid,
            object_id=row["object_id"],
            image_id=row["image_id"],
            embedding_state=row["state"],
        )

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
        if (
            type(stamp) not in (int, float)
            or not math.isfinite(stamp)
            or not 0 < stamp <= time.time() + 300
        ):
            raise ValueError("invalid observation timestamp; synchronize device clocks")
        extra = details(body)
        if (
            kind == "object"
            and name.casefold() in ("unknown", "unknown object")
            and identity == name
        ):
            identity = "unknown-" + event
        encoded = json.dumps(extra, sort_keys=True, allow_nan=False)
        digest = hashlib.sha256(
            json.dumps(body, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
        ).hexdigest()
        entity = hashlib.sha256((kind + "\0" + identity.casefold()).encode()).hexdigest()
        image = body.get("image_b64")
        with self.lock, self.connect() as db:
            db.execute("BEGIN IMMEDIATE")
            old = db.execute(
                "SELECT digest,memory_id FROM events WHERE event_id=?", (event,)
            ).fetchone()
            if old:
                if old["digest"] != digest:
                    raise ValueError("conflicting event id")
                return self.receipt(old["memory_id"], event, "replayed")
            raw = decode_image(image, original=True) if image is not None else None
            sha = hashlib.sha256(raw).hexdigest() if raw is not None else None
            current = db.execute(
                "SELECT * FROM memories WHERE entity=? ORDER BY last_seen DESC,id DESC LIMIT 1",
                (entity,),
            ).fetchone()
            # Only merge identical observations within the same explicitly named identity.
            # Similar-looking items/places are never auto-merged. An older, out-of-order
            # observation cannot overwrite a more recent location.
            same = (
                current
                and kind not in ("experience", "failure")
                and not extra.get("important")
                and current["details"] == encoded
                and all(
                    current[k] == v
                    for k, v in (
                        ("name", name),
                        ("location", location),
                        ("note", note),
                        ("source", source),
                        ("image_sha", sha),
                    )
                )
            )
            if same and stamp >= current["last_seen"]:
                memory_id = current["id"]
                db.execute("UPDATE observations SET last_seen=? WHERE id=?", (stamp, memory_id))
                db.execute(
                    "UPDATE objects SET last_seen=max(last_seen,?) WHERE id=?",
                    (stamp, current["object_id"]),
                )
                status = "duplicate"
            else:
                memory_id = self.insert(
                    db,
                    entity=entity,
                    kind=kind,
                    name=name,
                    identity=identity,
                    note=note,
                    location=location,
                    source=source,
                    first=stamp,
                    last=stamp,
                    raw=raw,
                    extra=extra,
                )
                status = "stored"
            db.execute("INSERT INTO events VALUES (?,?,?)", (event, digest, memory_id))
        if self.asynchronous:
            self.wakeup.set()
        else:
            self.process(memory_id)
        return self.receipt(memory_id, event, status)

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
        vector = normalized(
            (
                self.embedder.image(decode_image(image))
                if image is not None
                else self.embedder.text(query, query=True)
            ),
            self.dim,
        )
        clauses, params = [], []
        verified = body.get("solutions_only", False)
        if type(verified) is not bool:
            raise ValueError("invalid solution filter")
        if verified:
            clauses.append("m.kind='experience' AND r.memory_id IS NOT NULL")
            history = True
        if "map_id" in body:
            validate(body["map_id"], LABEL)
            clauses.append("m.map_id=?")
            params.append(body["map_id"])
        if not history:
            clauses.append(LATEST)
        if kind == "place":
            clauses.append("m.kind IN ('location','landmark')")
        elif kind:
            clauses.append("m.kind=?")
            params.append(kind)
        if location:
            clauses.append("m.location=? COLLATE NOCASE")
            params.append(location)
        # Filter eligible observations and score normalized float32 BLOBs in SQLite.
        clauses.append("m.state='ready'")
        if image is not None:
            clauses.append("v.modality='image'")
        sql = SELECT.format(
            extra="v.modality AS matched_by,1-vec_distance_cosine(v.vector,?) AS similarity,"
        )
        sql += " JOIN embeddings v ON v.observation_id=m.id WHERE " + " AND ".join(clauses)
        sql = """WITH scored AS (""" + sql + """), ranked AS (
            SELECT *,row_number() OVER(PARTITION BY id ORDER BY similarity DESC,matched_by) AS rank
            FROM scored) SELECT * FROM ranked WHERE rank=1
            ORDER BY similarity DESC,last_seen DESC,id DESC LIMIT ?"""
        with self.connect() as db:
            candidates = [
                dict(
                    public(row),
                    similarity=round(max(-1.0, min(1.0, row["similarity"])), 6),
                    matched_by=row["matched_by"],
                )
                for row in db.execute(sql, [vector.tobytes(), *params, limit])
            ]
        return {
            "candidates": candidates,
            "model": self.embedder.index_id,
            "execution_allowed": False,
            "note": "Similarity is not confidence, verified identity, pose or authorization. Re-observe before using a memory.",
        }

    def lookup(self, body):
        action = body.get("action")
        schema = dict(
            action=LABEL,
            limit=LIMIT,
            identity=LABEL,
            name=LABEL,
            kind=LABEL,
            map_id=LABEL,
            near_xy_m=XY,
            near_gps=fields(GPS),
            radius_m=dict(NUMBER, minimum=0),
            offset=dict(type="integer", minimum=0),
        )
        validate(body, fields(schema, ("action",)))
        if action not in ("history", "objects", "nearby"):
            raise ValueError("unsupported lookup")
        xy, gps = body.get("near_xy_m"), body.get("near_gps")
        if (xy and not body.get("map_id")) or (xy and gps) or (action == "nearby" and not xy):
            raise ValueError("select one reference, map XY needs map_id")
        if action == "objects" and not body.get("name"):
            raise ValueError("object name required")
        if action == "history" and (not body.get("identity") or gps or xy):
            raise ValueError("history requires a single identity")
        if action == "objects":
            body = dict(body, kind="object")
        where = [] if action == "history" else [LATEST]
        params = []
        for key in ("name", "identity", "kind"):
            if key in body:
                where.append(f"m.{key}=? COLLATE NOCASE")
                params.append(body[key].strip())
        if "map_id" in body:
            where.append("m.map_id=?")
            params.append(body["map_id"])
        sql = (
            SELECT.format(extra="")
            + " WHERE "
            + " AND ".join(where)
            + " ORDER BY m.last_seen DESC,m.id DESC"
        )
        limit = body.get("limit", 10)
        ambiguous = False
        with self.connect() as db:
            db.execute("BEGIN")
            if not (xy or gps):
                rows = db.execute(
                    sql + " LIMIT ? OFFSET ?", [*params, limit, body.get("offset", 0)]
                )
                hits = [public(row) for row in rows]
            else:

                def measured():
                    for row in db.execute(sql, params):
                        item = public(row)
                        if item.get("quantity") == 0:
                            continue
                        if gps and "gps" in item:
                            d = distance(gps, item["gps"])
                            item["uncertainty_m"] = gps["accuracy_m"] + item["gps"]["accuracy_m"]
                        elif xy and "position_m" in item:
                            d = math.dist(xy, item["position_m"][:2])
                        else:
                            continue
                        if math.isfinite(d) and d <= body.get("radius_m", math.inf):
                            yield dict(item, distance_m=d)

                hits = heapq.nsmallest(limit, measured(), key=lambda x: x["distance_m"])
                if gps and hits:
                    first = hits[0]
                    # Even a distant observation may overlap the closest given poor GPS.
                    ambiguous = any(
                        other["memory_id"] != first["memory_id"]
                        and other["distance_m"] - other["uncertainty_m"]
                        <= first["distance_m"] + first["uncertainty_m"]
                        for other in measured()
                    )
        result = dict(candidates=hits, execution_allowed=False)
        if xy or gps:
            result["distance_basis"] = "GPS" if gps else "map XY"
            result["distance_is_route"] = False
        if gps and hits:
            result["ambiguous"] = ambiguous
        return result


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
            payload = (
                json.dumps(data, allow_nan=False).encode()
                if content_type == "application/json"
                else data
            )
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
            elif self.path.startswith(("/v1/images/", "/v2/images/")):
                sha = self.path.split("/")[-1]
                try:
                    raw = memory.get_image(sha) if HEX64.fullmatch(sha) else None
                except (ValueError, OSError):
                    self.reply(409, {"error": "missing or damaged image"})
                    return
                if raw is None:
                    self.reply(404, {"error": "not found"})
                else:
                    if self.path.startswith("/v1/"):
                        raw = decode_image(base64.b64encode(raw).decode())
                    self.reply(
                        200, raw, "image/png" if raw.startswith(b"\x89PNG") else "image/jpeg"
                    )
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
                if self.path in ("/v1/store", "/v2/store"):
                    self.reply(200, memory.store(body))
                elif self.path == "/v1/lookup":
                    self.reply(200, memory.lookup(body))
                elif self.path in ("/v1/search", "/v2/search"):
                    self.reply(200, memory.search(body))
                else:
                    self.reply(404, {"error": "not found"})
            except (ValueError, TypeError, UnicodeError) as exc:
                self.reply(400, {"error": str(exc)[:200]})
            except Exception:
                self.reply(503, {"error": "memory processing unavailable"})

    return ThreadingHTTPServer(address, Handler)


def review(directory, memory_id, evidence, location=False):
    # Deliberately local to the MSI. Neither the network API nor Hermes grants verification.
    path = db_path(directory)
    if not path.is_file():
        raise ValueError("memory database missing")
    from contextlib import closing

    with closing(sqlite3.connect(path)) as db, db:
        db.row_factory = sqlite3.Row
        if location:
            record = db.execute(
                "SELECT * FROM memories WHERE id=? AND kind='object'", (memory_id,)
            ).fetchone()
            if not record or not (
                record["location"] or {"position_m", "gps"} & set(json.loads(record["details"]))
            ):
                raise ValueError("an object observation with a reported location is required")
            proof = (
                text_field(evidence, "review evidence", 2000, True)
                if evidence is not None
                else None
            )
            db.execute(
                "UPDATE locations SET verified_at=?, verification=? WHERE observation_id=?",
                (time.time() if proof else None, proof, memory_id),
            )
            return
        row = db.execute(
            "SELECT details FROM memories WHERE id=? AND kind='experience'", (memory_id,)
        ).fetchone()
        data = json.loads(row[0]) if row else {}
        if data.get("outcome") != "success" or not data.get("solution"):
            raise ValueError("only successful experiences with a solution can be reviewed")
        if evidence is None:
            db.execute("DELETE FROM lessons WHERE memory_id=?", (memory_id,))
        else:
            db.execute(
                "INSERT OR REPLACE INTO lessons VALUES (?,?,?)",
                (memory_id, text_field(evidence, "review evidence", 2000, True), time.time()),
            )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8095)
    parser.add_argument("--data-dir", default=str(Path.home() / "RobotMemory"))
    parser.add_argument("--device", default="cuda")
    parser.add_argument(
        "--revision", default=None, help="pin a Hugging Face commit for a stable embedding index"
    )
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument("--verify", type=int, metavar="MEMORY_ID")
    actions.add_argument("--revoke", type=int, metavar="MEMORY_ID")
    parser.add_argument("--evidence")
    parser.add_argument(
        "--location", action="store_true", help="review an object location instead of a remedy"
    )
    args = parser.parse_args()
    if args.verify is not None or args.revoke is not None:
        if args.verify is not None and not args.evidence:
            parser.error("--verify requires --evidence")
        review(
            args.data_dir,
            args.verify if args.verify is not None else args.revoke,
            args.evidence if args.verify is not None else None,
            args.location,
        )
        return
    token = os.environ.get("ROBOT_MEMORY_TOKEN", "")
    if len(token) < 24:
        parser.error("set ROBOT_MEMORY_TOKEN (at least 24 characters)")
    # Keep the first model revision pinned across restarts, including offline starts.
    index = revision_at(args.data_dir)
    if not args.revision and index and index.startswith(MODEL + "@"):
        args.revision = index.split("@")[1].split(":")[0]
    embedder = Gemma(args.device, args.revision)
    memory = Memory(args.data_dir, embedder, asynchronous=True)
    stop = threading.Event()
    with make_server((args.bind, args.port), token, memory) as server:
        thread = threading.Thread(target=memory.worker, args=(stop,), daemon=True)
        thread.start()
        print(f"Memory listening on {args.bind}:{args.port}, index={embedder.index_id}", flush=True)
        try:
            server.serve_forever()
        finally:
            stop.set()
            memory.wakeup.set()
            thread.join(timeout=5)


if __name__ == "__main__":
    main()
