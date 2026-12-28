"""MSI-only relational storage, original media files and recoverable embedding jobs."""

from contextlib import closing, contextmanager
from datetime import datetime, timezone
import hashlib
import io
import json
import os
from pathlib import Path
import sqlite3
import tempfile
import threading
import time

from PIL import Image
import sqlite_vec

from memory_fields import TASK

SCHEMA = """
CREATE TABLE IF NOT EXISTS metadata(key TEXT PRIMARY KEY,value TEXT NOT NULL);
CREATE TABLE IF NOT EXISTS images(
    id INTEGER PRIMARY KEY, sha TEXT NOT NULL UNIQUE, path TEXT NOT NULL UNIQUE,
    bytes INTEGER NOT NULL, width INTEGER NOT NULL, height INTEGER NOT NULL, format TEXT NOT NULL);
CREATE TABLE IF NOT EXISTS objects(
    id INTEGER PRIMARY KEY, entity TEXT UNIQUE NOT NULL, identity TEXT NOT NULL,
    first_seen REAL NOT NULL,last_seen REAL NOT NULL);
CREATE TABLE IF NOT EXISTS observations(
    id INTEGER PRIMARY KEY, object_id INTEGER REFERENCES objects(id), entity TEXT NOT NULL,
    kind TEXT NOT NULL, name TEXT NOT NULL, identity TEXT NOT NULL,
    note TEXT NOT NULL,source TEXT NOT NULL, first_seen REAL NOT NULL,last_seen REAL NOT NULL,
    image_id INTEGER REFERENCES images(id),important INTEGER NOT NULL,
    state TEXT NOT NULL DEFAULT 'pending',attempts INTEGER DEFAULT 0,next_retry REAL DEFAULT 0,
    last_error TEXT);
CREATE INDEX IF NOT EXISTS entity_time ON observations(entity,last_seen,id);
CREATE INDEX IF NOT EXISTS object_time ON observations(object_id,first_seen,id);
CREATE INDEX IF NOT EXISTS pending ON observations(state,next_retry);
CREATE INDEX IF NOT EXISTS by_image ON observations(image_id);
CREATE TABLE IF NOT EXISTS locations(
    observation_id INTEGER PRIMARY KEY REFERENCES observations(id),
    location TEXT NOT NULL, details TEXT NOT NULL, map_id TEXT,
    verified_at REAL, verification TEXT);
CREATE INDEX IF NOT EXISTS by_map ON locations(map_id);
CREATE TABLE IF NOT EXISTS experiences(
    observation_id INTEGER PRIMARY KEY REFERENCES observations(id),
    outcome TEXT,problem TEXT,solution TEXT,evidence TEXT);
CREATE TABLE IF NOT EXISTS lessons(
    memory_id INTEGER PRIMARY KEY REFERENCES experiences(observation_id),
    evidence TEXT NOT NULL, reviewed_at REAL NOT NULL);
CREATE TABLE IF NOT EXISTS embeddings(
    observation_id INTEGER NOT NULL REFERENCES observations(id),
    model TEXT NOT NULL, modality TEXT NOT NULL,dimensions INTEGER NOT NULL,
    vector BLOB NOT NULL CHECK(length(vector)=4*dimensions),
    PRIMARY KEY(observation_id,modality));
CREATE TABLE IF NOT EXISTS events(
    event_id TEXT PRIMARY KEY,digest TEXT NOT NULL,memory_id INTEGER NOT NULL REFERENCES observations(id));
CREATE VIEW IF NOT EXISTS memories AS
SELECT o.*,l.location,l.details,l.map_id,l.verified_at,i.sha AS image_sha,i.path AS image_path
FROM observations o JOIN locations l ON l.observation_id=o.id LEFT JOIN images i ON i.id=o.image_id;
"""


def db_path(root):
    return Path(root) / "database" / "memory.db"


def revision_at(root):
    path = db_path(root)
    if not path.exists():
        path = Path(root) / "memory.sqlite3"
    if path.is_file():
        with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)) as db:
            if db.execute("SELECT 1 FROM sqlite_master WHERE name='metadata'").fetchone():
                row = db.execute("SELECT value FROM metadata WHERE key='index_id'").fetchone()
                if row:
                    return row[0]


class Storage:
    def __init__(self, directory, embedder, asynchronous=False):
        self.root = Path(directory).resolve()
        for folder in ("database", "images", "incoming", "backups", "logs"):
            (self.root / folder).mkdir(mode=0o700, parents=True, exist_ok=True)
        self.db_path = db_path(self.root)
        self.embedder = embedder
        self.dim = embedder.dimensions
        self.lock = threading.RLock()
        self.jobs = threading.Lock()
        self.asynchronous = asynchronous
        self.wakeup = threading.Event()
        with self.connect() as db:
            db.executescript(SCHEMA)
            db.execute("BEGIN IMMEDIATE")
            for key, value in (("index_id", embedder.index_id), ("dimensions", str(self.dim))):
                db.execute("INSERT OR IGNORE INTO metadata VALUES(?,?)", (key, value))
                if (
                    db.execute("SELECT value FROM metadata WHERE key=?", (key,)).fetchone()[0]
                    != value
                ):
                    raise ValueError(
                        "database embedding model/dimensions differ; use a new database or reindex"
                    )
            if not db.execute("SELECT 1 FROM metadata WHERE key='layout'").fetchone():
                self.migrate(db)
                db.execute("INSERT INTO metadata VALUES('layout','2')")

    @contextmanager
    def connect(self):
        with closing(sqlite3.connect(self.db_path, timeout=15)) as db:
            db.row_factory = sqlite3.Row
            db.execute("PRAGMA foreign_keys=ON")
            db.enable_load_extension(True)
            try:
                sqlite_vec.load(db)
            finally:
                db.enable_load_extension(False)
            with db:
                yield db

    def image_bytes(self, relative, sha):
        path = (self.root / relative).resolve(strict=True)
        if not path.is_relative_to(self.root / "images"):
            raise ValueError("invalid image path")
        raw = path.read_bytes()
        if hashlib.sha256(raw).hexdigest() != sha:
            raise ValueError("image integrity check failed")
        return raw

    def save_image(self, db, raw, stamp):
        sha = hashlib.sha256(raw).hexdigest()
        old = db.execute("SELECT * FROM images WHERE sha=?", (sha,)).fetchone()
        if old:
            self.image_bytes(old["path"], sha)
            return old["id"]
        with Image.open(io.BytesIO(raw)) as image:
            width, height = image.size
            fmt = image.format
        date = datetime.fromtimestamp(stamp, timezone.utc).strftime("%Y/%m/%d")
        relative = "images/" + date + "/" + sha + (".png" if fmt == "PNG" else ".jpg")
        path = self.root / relative
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        if not path.parent.resolve().is_relative_to(self.root / "images"):
            raise ValueError("invalid storage directory")
        fd, tmp = tempfile.mkstemp(dir=self.root / "incoming")
        try:
            with os.fdopen(fd, "wb") as file:
                file.write(raw)
                file.flush()
                os.fsync(file.fileno())
            os.replace(tmp, path)
        finally:
            Path(tmp).unlink(missing_ok=True)
        return db.execute(
            "INSERT INTO images(sha,path,bytes,width,height,format) VALUES(?,?,?,?,?,?)",
            (sha, relative, len(raw), width, height, fmt),
        ).lastrowid

    def insert(
        self,
        db,
        *,
        entity,
        kind,
        name,
        identity,
        note,
        location,
        source,
        first,
        last,
        raw,
        extra,
        old_id=None
    ):
        obj = None
        if kind == "object":
            db.execute(
                """INSERT INTO objects(entity,identity,first_seen,last_seen) VALUES(?,?,?,?)
                      ON CONFLICT(entity) DO UPDATE SET first_seen=min(first_seen,excluded.first_seen),
                      last_seen=max(last_seen,excluded.last_seen)""",
                (entity, identity, first, last),
            )
            obj = db.execute("SELECT id FROM objects WHERE entity=?", (entity,)).fetchone()[0]
        image = self.save_image(db, raw, first) if raw else None
        mid = db.execute(
            """INSERT INTO observations
            (id,object_id,entity,kind,name,identity,note,source,first_seen,last_seen,image_id,important)
            VALUES(?,?,?,?,?,?,?,?,?,?,?,?)""",
            (
                old_id,
                obj,
                entity,
                kind,
                name,
                identity,
                note,
                source,
                first,
                last,
                image,
                extra.get("important", False),
            ),
        ).lastrowid
        db.execute(
            "INSERT INTO locations(observation_id,location,details,map_id) VALUES(?,?,?,?)",
            (
                mid,
                location,
                json.dumps(extra, sort_keys=True, allow_nan=False),
                extra.get("map_id"),
            ),
        )
        if kind in ("experience", "failure"):
            db.execute(
                "INSERT INTO experiences VALUES(?,?,?,?,?)",
                (mid, *(extra.get(key) for key in TASK)),
            )
        return mid

    def add_vector(self, db, mid, modality, vector):
        db.execute(
            "INSERT INTO embeddings VALUES(?,?,?,?,?)",
            (mid, self.embedder.index_id, modality, self.dim, vector),
        )

    def migrate(self, db):
        # Read-only import of the first feature branch's SQLite JPEGs and vectors.
        legacy = self.root / "memory.sqlite3"
        if not legacy.is_file():
            return
        with closing(sqlite3.connect(legacy.as_uri() + "?mode=ro", uri=True)) as old:
            old.row_factory = sqlite3.Row
            old.execute("BEGIN")
            meta = dict(old.execute("SELECT key,value FROM metadata"))
            if (
                meta.get("index_id") != self.embedder.index_id
                or int(meta["dimensions"]) != self.dim
            ):
                raise ValueError("legacy index uses a different model")
            for row in old.execute("""SELECT m.*,i.jpeg,i.vector FROM memories m
                              LEFT JOIN images i ON m.image_sha=i.sha ORDER BY m.id"""):
                if row["image_sha"] and hashlib.sha256(row["jpeg"]).hexdigest() != row["image_sha"]:
                    raise ValueError("legacy image checksum mismatch")
                mid = self.insert(
                    db,
                    old_id=row["id"],
                    entity=row["entity"],
                    kind=row["kind"],
                    name=row["name"],
                    identity=row["identity"],
                    note=row["note"],
                    location=row["location"],
                    source=row["source"],
                    first=row["first_seen"],
                    last=row["last_seen"],
                    raw=row["jpeg"],
                    extra={},
                )
                self.add_vector(db, mid, "text", row["text_vector"])
                if row["jpeg"]:
                    self.add_vector(db, mid, "image", row["vector"])
                db.execute("UPDATE observations SET state='ready' WHERE id=?", (mid,))
            db.executemany(
                "INSERT INTO events VALUES(?,?,?)",
                old.execute("SELECT event_id,digest,memory_id FROM events"),
            )

    def process(self, mid):
        with self.jobs:
            with self.connect() as db:
                row = db.execute(
                    "SELECT * FROM memories WHERE id=? AND state='pending'", (mid,)
                ).fetchone()
                if row is None:
                    return
                cached = db.execute(
                    """SELECT e.vector FROM embeddings e JOIN observations o ON o.id=e.observation_id
                         WHERE o.image_id=? AND e.modality='image' LIMIT 1""",
                    (row["image_id"],),
                ).fetchone()
            try:
                # Model work never holds a database transaction.
                vectors = self.encode(row, cached)
                with self.connect() as db:
                    db.execute("BEGIN IMMEDIATE")
                    if db.execute(
                        """UPDATE observations SET state='ready',last_error=NULL
                                WHERE id=? AND state='pending'""",
                        (mid,),
                    ).rowcount:
                        for key, vector in vectors.items():
                            self.add_vector(db, mid, key, vector)
            except Exception as exc:
                with self.connect() as db:
                    retry = time.time() + min(300, 5 * 2 ** min(6, row["attempts"]))
                    db.execute(
                        """UPDATE observations SET attempts=attempts+1,last_error=?,next_retry=?
                               WHERE id=? AND state='pending'""",
                        (type(exc).__name__, retry, mid),
                    )

    def retry(self, limit=10, force=False):
        with self.connect() as db:
            ids = db.execute(
                """SELECT id FROM observations WHERE state='pending' AND (next_retry<=? OR ?)
                             ORDER BY next_retry,id LIMIT ?""",
                (time.time(), force, limit),
            ).fetchall()
        for row in ids:
            self.process(row[0])
        return len(ids)

    def worker(self, stop):
        while not stop.is_set():
            try:
                if self.retry(limit=1):
                    continue
            except sqlite3.Error:
                pass
            self.wakeup.wait(2)
            self.wakeup.clear()

    def get_image(self, sha):
        with self.connect() as db:
            row = db.execute("SELECT path FROM images WHERE sha=?", (sha,)).fetchone()
        return self.image_bytes(row[0], sha) if row else None

    def stats(self):
        with self.connect() as db:
            result = {
                key: db.execute("SELECT count(*) FROM " + table).fetchone()[0]
                for key, table in (
                    ("memories", "observations"),
                    ("unique_images", "images"),
                    ("acknowledged_events", "events"),
                    ("embeddings", "embeddings"),
                    ("objects", "objects"),
                    ("lessons", "lessons"),
                )
            }
            result["pending_embeddings"] = db.execute(
                "SELECT count(*) FROM observations WHERE state='pending'"
            ).fetchone()[0]
            result["failed_embeddings"] = db.execute(
                "SELECT count(*) FROM observations WHERE state='pending' AND last_error IS NOT NULL"
            ).fetchone()[0]
            result["image_bytes"] = db.execute(
                "SELECT coalesce(sum(bytes),0) FROM images"
            ).fetchone()[0]
            result["sqlite_vec"] = db.execute("SELECT vec_version()").fetchone()[0]
        return dict(
            result,
            api_version=2,
            model=self.embedder.index_id,
            dimensions=self.dim,
            database_bytes=self.db_path.stat().st_size,
        )
