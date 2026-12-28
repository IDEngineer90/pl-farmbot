"""Exercise real sqlite-vec, media integrity, retries and legacy import."""

import base64
from contextlib import closing
import hashlib
import json
from pathlib import Path
import sqlite3
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from robot_memory_client import observation
from robot_memory_server import Memory, review
from test_robot_memory import FakeEmbedder, photo


class StorageTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.mem = Memory(self.root, FakeEmbedder())

    def test_original_bytes_and_vectors(self):
        raw = photo("red")
        reply = self.mem.store(observation("object", "drill", image=raw))
        hit = self.mem.search(dict(query="drill"))["candidates"][0]
        self.assertEqual(reply["observation_id"], hit["observation_id"])
        self.assertEqual(self.mem.get_image(hit["image_sha"]), base64.b64decode(raw))
        self.assertTrue(hit["image_path"].startswith("images/"))
        self.assertEqual(self.mem.db_path, self.root / "database/memory.db")
        with self.mem.connect() as db:
            self.assertEqual(
                {r[0] for r in db.execute("SELECT modality FROM embeddings")}, {"image", "text"}
            )
            self.assertNotIn("jpeg", [r["name"] for r in db.execute("PRAGMA table_info(images)")])
            self.assertEqual(db.execute("PRAGMA foreign_key_check").fetchall(), [])
        (self.root / hit["image_path"]).write_bytes(b"corrupt")
        with self.assertRaisesRegex(ValueError, "integrity"):
            self.mem.get_image(hit["image_sha"])

    def test_failed_embedding_keeps_observation_then_recovers_on_restart(self):
        with patch.object(FakeEmbedder, "image", side_effect=RuntimeError("model busy")):
            receipt = self.mem.store(observation("object", "drill", "bench", image=photo("blue")))
        self.assertEqual(receipt["embedding_state"], "pending")
        self.assertEqual(self.mem.stats()["failed_embeddings"], 1)
        self.assertEqual(self.mem.stats()["embeddings"], 0)
        record = self.mem.lookup(dict(action="objects", name="drill"))["candidates"][0]
        self.assertEqual(record["location"], "bench")
        self.assertTrue((self.root / record["image_path"]).exists())
        restored = Memory(self.root, FakeEmbedder())
        self.assertEqual(restored.retry(force=True), 1)
        self.assertEqual(restored.stats()["pending_embeddings"], 0)
        self.assertEqual(restored.stats()["embeddings"], 2)
        self.assertEqual(
            restored.search(dict(image_b64=photo("blue")))["candidates"][0]["name"], "drill"
        )

    def test_real_worker_async(self):
        service = Memory(self.root, FakeEmbedder(), asynchronous=True)
        reply = service.store(observation("object", "drill"))
        self.assertEqual(reply["embedding_state"], "pending")
        stop = threading.Event()
        worker = threading.Thread(target=service.worker, args=(stop,), daemon=True)
        worker.start()
        try:
            for _ in range(100):
                if not service.stats()["pending_embeddings"]:
                    break
                time.sleep(0.02)
            self.assertEqual(service.stats()["embeddings"], 1)
        finally:
            stop.set()
            service.wakeup.set()
            worker.join(2)

    def test_important_repeats_and_distinct_unknowns(self):
        def save(name, important=False):
            return self.mem.store(
                dict(
                    observation("object", name, image=photo("red")),
                    details={"important": important},
                )
            )

        self.assertNotEqual(save("unknown")["object_id"], save("unknown")["object_id"])
        a, b = save("drill", True), save("drill", True)
        self.assertNotEqual(a["observation_id"], b["observation_id"])
        self.assertEqual(a["object_id"], b["object_id"])
        self.assertEqual(self.mem.stats()["unique_images"], 1)

    def test_location_review_and_moved_object(self):
        store = lambda place, x: self.mem.store(
            dict(
                observation("object", "drill", place),
                details=dict(map_id="warehouse", position_m=[x, 1, 2]),
            )
        )
        first = store("bench", 1)
        review(self.root, first["memory_id"], "visual check", location=True)
        second = store("shelf", 2)

        def current():
            return self.mem.search(dict(query="drill"))["candidates"][0]

        self.assertEqual(current()["location"], "shelf")
        self.assertEqual(current()["last_verified_location"]["location"], "bench")
        self.assertEqual(current()["last_verified_location"]["position_m"], [1, 1, 2])
        self.assertIsNone(current()["location_verified_at"])
        review(self.root, second["memory_id"], "repeat sighting", location=True)
        self.assertEqual(current()["last_verified_location"]["location"], "shelf")
        review(self.root, second["memory_id"], None, location=True)
        self.assertEqual(current()["last_verified_location"]["location"], "bench")

    def test_upgrade_is_read_only_and_once(self):
        root = self.root / "old"
        root.mkdir()
        old = root / "memory.sqlite3"
        with closing(sqlite3.connect(old)) as db, db:
            db.executescript("""
            CREATE TABLE metadata(key,value);
            CREATE TABLE memories(id,entity,kind,name,identity,location,note,source,first_seen,last_seen,image_sha,text_vector);
            CREATE TABLE images(sha,jpeg,vector);
            CREATE TABLE events(event_id,digest,memory_id);
            INSERT INTO events VALUES('abc','digest',6);
            """)
            db.executemany(
                "INSERT INTO metadata VALUES(?,?)",
                [("index_id", FakeEmbedder.index_id), ("dimensions", "3")],
            )
            vector = FakeEmbedder().text("red").astype("<f4").tobytes()
            raw = base64.b64decode(photo("red"))
            sha = hashlib.sha256(raw).hexdigest()
            db.execute("INSERT INTO images VALUES(?,?,?)", (sha, raw, vector))
            db.execute(
                "INSERT INTO memories VALUES(6,'a','object','drill','drill','bench','','test',100,200,?,?)",
                (sha, vector),
            )
        before = old.read_bytes()
        for _ in range(2):
            migrated = Memory(root, FakeEmbedder())
            self.assertEqual(migrated.stats()["acknowledged_events"], 1)
            self.assertEqual(
                migrated.search({"query": "drill"})["candidates"][0]["observation_id"], 6
            )
            self.assertEqual(migrated.get_image(sha), raw)
            self.assertEqual(old.read_bytes(), before)
