"""Exercise both Hermes clients against a real local HTTP/SQLite service."""

import base64
import json
import os
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from test_task_tools import register, ops, adv, tools
from test_robot_memory import TOKEN, FakeEmbedder, photo
from robot_memory_server import Memory, make_server, review
from robot_memory_client import Client
from robot_memory_tools import MAP_TOOLS, TOOLS
from robot_memory import register as register_laptop


class SharedMemoryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.pi = {}
        cls.laptop = {}
        register(NS(register_tool=lambda **k: cls.pi.update({k["name"]: k["handler"]})))
        with patch.dict(os.environ, ROBOT_MEMORY_MAP_READS="0"):
            register_laptop(
                NS(register_tool=lambda **k: cls.laptop.update({k["name"]: k["handler"]}))
            )

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.msi = self.root / "msi"
        self.captures = self.root / "captures"
        self.captures.mkdir()
        self.mem = Memory(self.msi, FakeEmbedder())
        server = make_server(("127.0.0.1", 0), TOKEN, self.mem)
        th = threading.Thread(target=server.serve_forever, args=(0.02,), daemon=True)
        th.start()
        self.addCleanup(server.server_close)
        self.addCleanup(th.join, 2)
        self.addCleanup(server.shutdown)
        env = dict(
            ROBOT_MEMORY_TOKEN=TOKEN,
            ROBOT_MEMORY_URL=f"http://127.0.0.1:{server.server_port}",
            ROBOT_MEMORY_CAPTURES=str(self.captures),
            ROBOT_MEMORY_OUTBOX=str(self.root / "outbox"),
        )
        for c in (
            patch.dict(os.environ, env),
            patch.object(tools, "_CAPTURES_DIR", str(self.captures)),
            patch.object(ops, "ROOT", self.root),
            patch.object(adv, "PROJECT", self.root),
        ):
            c.start()
            self.addCleanup(c.stop)

    def call(self, op, laptop=False, **args):
        result = json.loads((self.laptop if laptop else self.pi)["memory_" + op](args))
        if "error" not in result:
            self.assertIs(result["execution_allowed"], False)
        return result

    def test_registration(self):
        self.assertTrue(set(TOOLS) <= set(self.pi))
        self.assertEqual(set(self.laptop), set(TOOLS) - MAP_TOOLS)
        for plugin, names in (("rover_control", TOOLS), ("robot_memory", self.laptop)):
            manifest = (
                Path(__file__).parent / "hermes_plugin" / plugin / "plugin.yaml"
            ).read_text()
            for name in names:
                self.assertIn("  - " + name + "\n", manifest)

    def test_visual_and_text_across_clients(self):
        path = self.captures / "red.png"
        path.write_bytes(base64.b64decode(photo("red")))
        self.call("store_observation", name="wrench", image_path=str(path))
        self.call("store_observation", laptop=True, name="charger")
        self.assertEqual(
            self.call("search", laptop=True, query="spanner")["candidates"][0]["name"], "wrench"
        )
        self.assertEqual(
            self.call("search_image", laptop=True, image_path=str(path))["candidates"][0]["name"],
            "wrench",
        )
        self.assertEqual(self.call("status")["server"]["unique_images"], 1)
        outside = self.root / "secret.png"
        outside.write_bytes(path.read_bytes())
        for laptop in (False, True):
            self.assertIn(
                "error", self.call("search_image", laptop=laptop, image_path=str(outside))
            )

    def test_history_and_current(self):
        for location in ("door", "shelf"):
            self.call("store_observation", name="tray", identity="tray-1", location=location)
        self.call("store_observation", name="tray", identity="tray-2", location="barn")
        current = self.call("find_object", name="tray", laptop=True)["candidates"]
        self.assertEqual([r["location"] for r in current], ["barn", "shelf"])
        history = self.call("get_history", identity="tray-1")["candidates"]
        self.assertEqual([r["location"] for r in history], ["shelf", "door"])
        self.assertFalse(history[0]["verified_current"])

    def test_gps_rank_ambiguity_and_depletion(self):
        ref = dict(latitude=0, longitude=0, accuracy_m=2)
        for i, x in enumerate([0.0001, 0.0002, 0.00001, 0.001]):
            self.call(
                "store_observation",
                name="tray",
                identity=str(i),
                quantity=0 if i == 2 else 5,
                gps=dict(ref, longitude=x, accuracy_m=120 if i == 3 else 1),
            )
        r = self.call("find_object", name="tray", near_gps=ref, limit=1)
        self.assertTrue(r["ambiguous"])
        self.assertAlmostEqual(r["candidates"][0]["distance_m"], 11.1195, places=3)
        self.assertIn(
            "error", self.call("store_observation", name="tray", gps=dict(ref, latitude=100))
        )

    def test_solution_review_is_local_and_revocable(self):
        failed = self.call(
            "store_experience", task="find charger", problem="no dock", outcome="failure"
        )
        self.assertEqual(
            self.call("search_failures", query="charger")["candidates"][0]["memory_id"],
            failed["memory_id"],
        )
        with self.assertRaises(ValueError):
            review(self.msi, failed["memory_id"], "bad")
        info = dict(
            task="find charger", problem="no dock", outcome="success", solution="recheck shelf"
        )
        self.assertIn("error", self.call("store_experience", **info, verified=True))
        mid = self.call("store_experience", **info)["memory_id"]

        def solutions():
            return self.call("find_solution", query="charger", laptop=True)["candidates"]

        self.assertEqual(solutions(), [])
        review(self.msi, mid, "checked manually")
        self.call("store_experience", **info)
        self.assertEqual([h["memory_id"] for h in solutions()], [mid])
        review(self.msi, mid, None)
        self.assertEqual(solutions(), [])

    def test_queue_after_ack_loss(self):
        real = Client.store

        def lost(client, record):
            real(client, record)
            raise TimeoutError()

        with patch.object(Client, "store", lost):
            result = self.call("store_observation", name="tray")
            self.assertEqual(result["status"], "queued")
        self.assertEqual(self.call("sync")["sent"], 1)
        self.assertEqual(self.mem.stats()["acknowledged_events"], 1)

    def map(self, **changes):
        stamp = time.time()
        shared = dict(
            verified=True,
            source="rtabmap",
            map_id="warehouse",
            timestamp=stamp,
            native_session="a" * 32,
            camera_session="b" * 32,
            sequence=1,
            grid_timestamp=stamp,
            fix_timestamp=stamp,
        )
        grid = dict(shared, resolution_m=0.1, origin_m=[0, 0], cells=[[0] * 10 for _ in range(10)])
        pose = dict(shared, x_m=0.5, y_m=0.5, yaw_deg=15, tracking_ok=True, position_error_m=0.03)
        pose.update(changes)
        ops.write(
            self.root / "navigation_config.json",
            dict(verified=True, max_pose_error_m=0.1, footprint_radius_m=0.2),
        )
        ops.write(self.root / "local_map.json", grid)
        ops.write(self.root / "localization.json", pose)

    def test_missing_or_stale_map_does_not_disable_memory(self):
        self.assertIn("error", self.call("nearby"))
        for mismatch in [
            dict(verified=False),
            dict(map_id="barn"),
            dict(sequence=2),
            dict(tracking_ok=False),
            dict(timestamp=time.time() - 1),
            dict(native_session="c" * 32),
            dict(grid_timestamp=1),
        ]:
            self.map(**mismatch)
            self.assertIn("error", self.call("store_mapped_observation", name="fork"))
        self.assertEqual(self.call("store_observation", name="door")["status"], "stored")
        self.assertEqual(self.mem.stats()["memories"], 1)

    def test_separate_mapping_checkout(self):
        handlers = {}
        self.map()
        with patch.dict(
            os.environ,
            ROBOT_MEMORY_MAP_READS="1",
            ROVER_RUNTIME_DIR=str(self.root),
            ROVER_PROJECT_DIR=str(self.root),
        ):
            register_laptop(
                NS(register_tool=lambda **k: handlers.update({k["name"]: k["handler"]}))
            )
            self.assertEqual(set(handlers), set(TOOLS))
            result = json.loads(handlers["memory_store_mapped_observation"]({"name": "door"}))
            self.assertEqual(result["status"], "stored")
            self.assertEqual(
                self.call("find_object", name="door")["candidates"][0]["map_id"], "warehouse"
            )

    def test_measured_position_separate_from_observer(self):
        self.map()
        self.call("store_mapped_observation", name="tray", position_m=[1.5, 0.5, 0.85])
        self.call("store_mapped_observation", name="unmeasured")
        self.call(
            "store_observation", name="different", map_id="other", position_m=[0.5, 0.5, 0.85]
        )
        results = self.call("nearby", radius_m=2)["candidates"]
        self.assertEqual([r["name"] for r in results], ["tray"])
        self.assertEqual(results[0]["distance_m"], 1)
        self.assertEqual(results[0]["observer_pose"]["x_m"], 0.5)
        self.assertEqual(results[0]["native_session"], "a" * 32)
        self.assertEqual(self.call("nearby", radius_m=0.2)["candidates"], [])
        self.assertIn("error", self.call("store_observation", name="bad", position_m=[1, 2, 3]))
        self.assertIn(
            "error", self.call("store_observation", name="bad", map_id="a", position_m=[1, True, 3])
        )

    def test_discovery_import_offline_and_idempotent(self):
        args = dict(exploration_id="a" * 32, discovery_id="d" * 32)
        record = dict(
            object="tray",
            discovery_id="d" * 32,
            map_id="barn",
            position_m=[1, 2, 0.8],
            observed_at=time.time() - 300,
            observer_pose=dict(x_m=2, y_m=3, yaw_deg=4),
            quantity=7,
        )
        ops.write(
            self.root / "explorations" / ("a" * 32 + ".json"),
            dict(
                exploration_id="a" * 32,
                native_session="b" * 32,
                map_id="barn",
                discoveries=[record],
            ),
        )
        self.assertEqual(self.call("import_discovery", **args)["status"], "stored")
        self.assertEqual(self.call("import_discovery", **args)["status"], "replayed")
        hit = self.call("find_object", name="tray", near_xy_m=[1, 2], map_id="barn")["candidates"][
            0
        ]
        self.assertEqual(hit["observed_at"], record["observed_at"])
        self.assertEqual(hit["quantity"], 7)
        self.assertEqual(hit["distance_m"], 0)
        self.assertIn(
            "error", self.call("import_discovery", exploration_id="../x", discovery_id="d" * 32)
        )
