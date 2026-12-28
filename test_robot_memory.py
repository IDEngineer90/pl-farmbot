"""Hardware/model-free integration tests of the real SQLite + HTTP transport."""
import base64
import io
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
import urllib.error
import urllib.request

import numpy as np
from PIL import Image

from robot_memory_client import Client, Outbox, observation, image_payload
from robot_memory_server import Memory, make_server

TOKEN = "test-token-012345678901234567890"


def photo(color):
    buf = io.BytesIO()
    Image.new("RGB", (64, 64), color).save(buf, "PNG")
    return base64.b64encode(buf.getvalue()).decode()


class FakeEmbedder:
    """Deterministic stub; not a claim about real model quality."""
    dimensions = 3
    index_id = "synthetic-test-v1"
    def text(self, text, query=False):
        low = text.lower()
        if any(t in low for t in ("wrench", "spanner", "red", "toolbox")):
            return np.array([1, 0, 0])
        if "charger" in low or "blue" in low:
            return np.array([0, 1, 0])
        return np.array([0, 0, 1])
    def image(self, jpg):
        with Image.open(io.BytesIO(jpg)) as image:
            r, g, b = image.getpixel((0, 0))
        return np.array([1, 0, 0]) if r > b else np.array([0, 1, 0])


class MemoryTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.mem = Memory(self.root / "msi", FakeEmbedder())
        self.server = make_server(("127.0.0.1", 0), TOKEN, self.mem)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.thread.join, 2)
        self.addCleanup(self.server.shutdown)
        self.client = Client("http://127.0.0.1:" + str(self.server.server_port), TOKEN)
        self.outbox = Outbox(self.root / "pi")

    def test_text_query_finds_image_and_named_location(self):
        self.client.store(observation("object", "wrench", "shelf 1", image=photo("red")))
        self.client.store(observation("object", "charger", "entrance", image=photo("blue")))
        hit = self.client.search(query="spanner", kind="object")["candidates"][0]
        self.assertEqual(hit["name"], "wrench")
        self.assertEqual(hit["location"], "shelf 1")
        self.assertFalse(hit["verified_current"])
        self.assertFalse(self.client.search(query="spanner")["execution_allowed"])

    def test_image_place_lookup_excludes_objects_and_unpictured_places(self):
        self.client.store(observation("landmark", "blue door", "entrance", image=photo("blue")))
        self.client.store(observation("location", "symbolic only"))
        self.client.store(observation("object", "blue toolbox", "storage", image=photo("blue")))
        hits = self.client.search(image_b64=photo("blue"), kind="place")["candidates"]
        self.assertEqual([r["name"] for r in hits], ["blue door"])

    def test_exact_duplicate_and_replay_saves_one_image(self):
        stamp = time.time() - 5
        a = observation("object", "wrench", "shelf", image=photo("red"), observed_at=stamp)
        self.assertEqual(self.client.store(a)["status"], "stored")
        self.assertEqual(self.client.store(a)["status"], "replayed")
        b = dict(a, event_id="a"*32, observed_at=stamp+1)
        self.assertEqual(self.client.store(b)["status"], "duplicate")
        stats = self.client.stats()
        self.assertEqual((stats["memories"], stats["unique_images"], stats["acknowledged_events"]), (1, 1, 2))
        self.assertEqual(self.client.search(query="wrench")["candidates"][0]["observed_at"], stamp+1)
        with self.assertRaises(urllib.error.HTTPError):
            self.client.store(dict(a, note="different payload"))

    def test_distinct_identities_not_merged(self):
        for identity in ("wrench A", "wrench B"):
            self.client.store(observation("object", "wrench", "same shelf", image=photo("red"), identity=identity))
        self.assertEqual(self.client.stats()["unique_images"], 1)
        self.assertEqual(len(self.client.search(query="wrench")["candidates"]), 2)

    def test_moved_object_and_late_delivery_do_not_overwrite_latest(self):
        stamp = time.time()-20
        self.client.store(observation("object", "wrench", "old", observed_at=stamp+5))
        self.client.store(observation("object", "wrench", "new", observed_at=stamp+10))
        self.client.store(observation("object", "wrench", "earlier", observed_at=stamp))
        result = self.client.search(query="wrench", kind="object")["candidates"]
        self.assertEqual([r["location"] for r in result], ["new"])
        history = self.client.search(query="wrench", include_history=True)["candidates"]
        self.assertEqual({r["location"] for r in history}, {"old", "new", "earlier"})
        self.assertEqual(self.client.search(query="wrench", location="old")["candidates"], [])

    def test_queue_persists_through_timeout_and_replay(self):
        record = observation("object", "wrench", "shelf", image=photo("red"))
        self.outbox.enqueue(record)
        with patch.object(self.client, "store", side_effect=TimeoutError):
            self.assertEqual(self.outbox.sync(self.client)["pending"], 1)
        # Simulate server committed but client lost ACK.
        self.client.store(record)
        again = Outbox(self.root / "pi")
        self.assertEqual(again.sync(self.client)["sent"], 1)
        self.assertEqual(again.stats()["pending"], 0)
        self.assertEqual(self.client.stats()["acknowledged_events"], 1)

    def test_queue_validates_ack_and_preserves_event(self):
        record = observation("object", "wrench", "shelf")
        self.outbox.enqueue(record)
        with patch.object(self.client, "request", return_value={"status": "stored", "event_id": "wrong"}):
            self.assertEqual(self.outbox.sync(self.client)["pending"], 1)

    def test_bad_event_quarantined_without_blocking_later_valid_event(self):
        invalid = observation("object", "wrench", "shelf", image="garbage")
        self.outbox.enqueue(invalid)
        self.outbox.enqueue(observation("object", "charger", "door"))
        result = self.outbox.sync(self.client)
        self.assertEqual((result["pending"], result["rejected"], result["sent"]), (0, 1, 1))
        self.assertGreater(result["rejected_payload_bytes"], 0)

    def test_token_and_model_version(self):
        bad = Client(self.client.url, "invalid-token-0123456789012345")
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            bad.stats()
        self.assertEqual(ctx.exception.code, 401)
        with patch.object(FakeEmbedder, "index_id", "different-index"):
            with self.assertRaises(ValueError):
                Memory(self.root / "msi", FakeEmbedder())

    def test_persistence_after_restart(self):
        self.client.store(observation("location", "charger", "door"))
        restored = Memory(self.root / "msi", FakeEmbedder())
        self.assertEqual(restored.search({"query": "charger"})["candidates"][0]["name"], "charger")

    def test_image_retrieval_requires_auth(self):
        self.client.store(observation("location", "door", image=photo("blue")))
        ref = self.client.search(query="door")["candidates"][0]["image_sha"]
        url = self.client.url + "/v1/images/" + ref
        with self.assertRaises(urllib.error.HTTPError):
            urllib.request.urlopen(url, timeout=1)
        request = urllib.request.Request(url, headers={"Authorization": "Bearer " + TOKEN})
        with urllib.request.urlopen(request, timeout=1) as response:
            self.assertEqual(response.headers["Content-Type"], "image/jpeg")
            self.assertTrue(response.read().startswith(b"\xff\xd8"))

    def test_invalid_input(self):
        for body in ({"query": "x", "image_b64": photo("red")}, {"query": "x", "limit": 21}):
            with self.assertRaises(urllib.error.HTTPError):
                self.client.search(**body)
        path = self.root / "file.txt"
        path.write_text("not an image")
        with self.assertRaises(ValueError):
            image_payload(path)


if __name__ == "__main__":
    unittest.main()
